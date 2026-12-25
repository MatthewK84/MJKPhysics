/** The numbers behind the plots and the instruments (#40). */
import assert from 'node:assert/strict';
import { test } from 'node:test';

import type { RotorShape } from '../../src/airframe/shape.ts';
import { CostMeter } from '../../src/cost.ts';
import { horizonTransform } from '../../src/hud/horizon.ts';
import { rangeFor, roundStep, ticks } from '../../src/plots/range.ts';
import { rotorNames } from '../../src/plots/rotor-names.ts';
import { signalsOf } from '../../src/plots/signals.ts';
import { GROUPS, GROUP_MS, Trace, firstGroup } from '../../src/plots/trace.ts';
import { History } from '../../src/time/history.ts';

/** A history with `value` of every 8 ms up to `lastMs`. */
function historyOf(lastMs: number, value: (timeMs: number) => number): History {
  const history = new History(60_000, 2, 0);
  const times = Array.from({ length: lastMs / 8 + 1 }, (_, slot) => slot * 8);
  history.add(Float64Array.from(times.flatMap((ms) => [ms / 1000, value(ms)])));
  return history;
}

/** The trace of what `history` has up to `endMs`. */
function traced(history: History, endMs: number, wraps = false): Trace {
  const trace = new Trace();
  trace.read({ history, column: 1, wraps }, endMs);
  return trace;
}

void test('a step is 1, 2 or 5 times a power of ten', () => {
  const steps = [0.0013, 0.02, 0.3, 1, 2.1, 7, 49.9, 120].map(roundStep);
  const wanted = [0.002, 0.02, 0.5, 1, 5, 10, 50, 200];
  steps.forEach((step, index) => {
    assert.ok(Math.abs(step - (wanted[index] ?? 0)) < 1e-9, String(step));
  });
});

void test('a range holds every value and at least the least span, between round numbers', () => {
  const limits = { leastSpan: 6, positive: false };
  for (const [low, high] of [
    [0, 0],
    [-179, 180],
    [3.1, 3.2],
    [-0.001, 47],
    [1e4, 1.9e4],
  ] as const) {
    const range = rangeFor(low, high, limits);
    assert.ok(range.low <= low && range.high >= high, `${String(low)} to ${String(high)}`);
    assert.ok(range.high - range.low >= 6);
    const parts = (range.high - range.low) / range.step;
    assert.ok(Math.abs(parts - Math.round(parts)) < 1e-6);
    assert.ok(parts >= 2 && parts <= 8, String(parts));
  }
});

void test('a steady value does not look restless, and a thrust is never below zero', () => {
  const steady = rangeFor(18_545, 18_549, { leastSpan: 200, positive: true });
  assert.ok(steady.high - steady.low >= 1854);
  assert.equal(rangeFor(0, 0.001, { leastSpan: 0.02, positive: true }).low, 0);
  assert.ok(rangeFor(0, 0.001, { leastSpan: 0.02, positive: false }).low < 0);
  // A braking motor gives current back.
  assert.ok(rangeFor(-1.2, 15, { leastSpan: 0.02, positive: true }).low <= -1.2);
});

void test('the numbers beside the grid have the decimals they need, and zero has no sign', () => {
  const texts = (low: number, high: number, step: number): readonly string[] =>
    ticks({ low, high, step }).map(({ text }) => text);
  assert.deepEqual(texts(-0.1, 0.1, 0.1), ['-0.1', '0.0', '0.1']);
  assert.deepEqual(texts(-20, 20, 20), ['-20', '0', '20']);
  assert.deepEqual(texts(0.06, 0.08, 0.01), ['0.06', '0.07', '0.08']);
  assert.deepEqual(texts(1000, 2000, 1000), ['1000', '2000']);
});

void test('a spike of one row is in its group, and only there', () => {
  const trace = traced(
    historyOf(12_000, (ms) => (ms === 6008 ? 50 : 1)),
    12_000,
  );
  const spiked = [...trace.high.keys()].filter((index) => trace.high[index] === 50);
  assert.deepEqual(spiked, [Math.floor(6008 / GROUP_MS) - firstGroup(12_000)]);
  assert.equal(trace.low[spiked[0] ?? -1], 1);
});

void test('a group has the same values as the window moves on', () => {
  const history = historyOf(20_000, (ms) => Math.sin(ms / 70));
  const [one, later] = [traced(history, 15_000), traced(history, 15_016)];
  const moved = firstGroup(15_016) - firstGroup(15_000);
  assert.deepEqual([...one.low.slice(moved, GROUPS - 2)], [...later.low.slice(0, -2 - moved)]);
});

void test('what is after the moment shown is left out, and before the start there is nothing', () => {
  const trace = traced(
    historyOf(12_000, (ms) => ms),
    4000,
  );
  assert.equal(firstGroup(4000), 0);
  assert.equal(trace.low[0], 0);
  assert.equal(Math.max(...[...trace.high].filter((value) => !Number.isNaN(value))), 4000);
  assert.ok(Number.isNaN(trace.high[GROUPS - 1]));
});

void test('a value that is not there leaves a gap, not a zero', () => {
  const trace = traced(
    historyOf(2000, (ms) => (ms < 320 || ms >= 640 ? 7 : Number.NaN)),
    2000,
  );
  const gap = [...trace.low.slice(0, 60).keys()].filter((index) => Number.isNaN(trace.low[index]));
  assert.deepEqual(gap, [10, 11, 12, 13, 14, 15, 16, 17, 18, 19]);
});

void test('an angle that goes on at the other end of its scale is not a line through the middle', () => {
  const history = historyOf(2000, (ms) => (ms < 1016 ? Math.PI - 0.01 : -Math.PI + 0.01));
  const group = Math.floor(1016 / GROUP_MS);
  assert.ok(Number.isNaN(traced(history, 2000, true).low[group]));
  assert.ok((traced(history, 2000).low[group] ?? 0) < -3);
});

void test('every line is a field of its own, and rotors keep their colors', () => {
  const signals = signalsOf(['FR', 'RL', 'FL', 'RR']);
  assert.equal(signals.length, 6);
  const fields = signals.flatMap(({ lines }) => lines.map(({ field }) => field));
  assert.equal(new Set(fields).size, fields.length);
  const colors = signals
    .filter(({ title }) => ['Motor speed', 'Thrust', 'Motor current'].includes(title))
    .map(({ lines }) => lines.map(({ name, color }) => `${name} ${color}`).join());
  assert.equal(new Set(colors).size, 1);
});

void test('rotors are called by their place, in the order of the state', () => {
  const rotor = (index: number, forward: number, right: number): RotorShape => ({
    index,
    hub: [forward, right, 0],
    axis: [0, 0, -1],
    spin: 'cw',
  });
  assert.deepEqual(
    rotorNames([rotor(1, -1, -1), rotor(0, 1, 1), rotor(3, -1, 1), rotor(2, 1, -1)]),
    ['FR', 'RL', 'FL', 'RR'],
  );
  assert.deepEqual(rotorNames([rotor(0, 1, 0), rotor(1, 1, 0)]), ['1', '2']);
  assert.deepEqual(rotorNames([rotor(0, -1, 0)]), ['motor']);
});

void test('banked right the horizon turns left, and with the nose up it is low', () => {
  assert.equal(horizonTransform(Math.PI / 6, Math.PI / 18), 'rotate(-30) translate(0 10.00)');
});

void test('the cost is the mean over a second, of ten pictures at the least', () => {
  const meter = new CostMeter();
  const means = Array.from({ length: 121 }, (_, picture) =>
    meter.add(picture * 20, picture % 2 === 0 ? 0.2 : 0.4),
  ).filter((mean) => mean !== undefined);
  assert.equal(means.length, 2);
  assert.ok(means.every((mean) => Math.abs(mean - 0.3) < 0.01));
  const slow = new CostMeter();
  const first = Array.from({ length: 12 }, (_, picture) => slow.add(picture * 500, 1));
  assert.deepEqual([first.indexOf(1), first.lastIndexOf(1)], [9, 9]);
});
