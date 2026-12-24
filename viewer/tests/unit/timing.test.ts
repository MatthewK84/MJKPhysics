/** The flight's clock, and the meter of the page's drawing (#34). */
import assert from 'node:assert/strict';
import { test } from 'node:test';

import { FrameRateMeter } from '../../src/frame-rate.ts';
import { Pacer, UPDATE_MS } from '../../src/physics/pacer.ts';

/** A pacer that starts at `atMs`, with nothing flown. */
function pacerFrom(atMs: number, speed = 1): Pacer {
  return new Pacer({ atMs, flightMs: 0, speed });
}

void test('a millisecond of the clock is a step, however uneven the updates', () => {
  const pacer = pacerFrom(1000);
  const updates = [1000.4, 1008.1, 1016.9, 1017, 1039.5, 1040];
  assert.deepEqual(
    updates.map((now) => pacer.due(now)),
    [0, 8, 8, 1, 22, 1],
  );
  assert.deepEqual(pacer.clock, { atMs: 1000, flightMs: 0, speed: 1 });
});

void test('at any speed, the steps add up to that many times the clock', () => {
  for (const speed of [0.1, 0.25, 0.5, 1, 2, 4]) {
    const pacer = new Pacer({ atMs: 0, flightMs: 300, speed });
    let flown = 0;
    for (let now = UPDATE_MS; now <= 4000; now += UPDATE_MS) {
      flown += pacer.due(now);
    }
    // 4000 times 0.1 can come out a hair under 400.
    assert.ok(Math.abs(flown - 4000 * speed) <= 1, `${String(speed)}: ${String(flown)}`);
  }
});

void test('a flight that is a little behind catches up over several updates, losing nothing', () => {
  const pacer = pacerFrom(0);
  let flown = pacer.due(200);
  assert.equal(flown, 32);
  let now = 200;
  for (let update = 0; update < 20; update += 1) {
    now += UPDATE_MS;
    flown += pacer.due(now);
  }
  assert.equal(flown, now);
  assert.equal(pacerFrom(0, 4).due(200), 128);
});

void test('a flight that is too far behind pauses, then goes on from where it was', () => {
  const pacer = pacerFrom(0);
  assert.equal(pacer.due(8), 8);
  assert.equal(pacer.due(60_000), 0);
  assert.deepEqual(pacer.clock, { atMs: 60_000, flightMs: 8, speed: 1 });
  assert.equal(pacer.due(60_008), 8);
});

void test('a clock that steps back never asks for steps to be undone', () => {
  const pacer = pacerFrom(100);
  assert.equal(pacer.due(108), 8);
  assert.equal(pacer.due(50), 0);
  assert.equal(pacer.due(116), 8);
});

void test('the meter reports each second: the frames in it and the longest wait', () => {
  const meter = new FrameRateMeter();
  assert.equal(meter.frame(0), undefined);
  for (let time = 20; time < 900; time += 20) {
    assert.equal(meter.frame(time), undefined);
  }
  // One wait of 120 ms, after 44 frames 20 ms apart.
  assert.deepEqual(meter.frame(1000), { framesPerSecond: 45, slowestMs: 120 });
  assert.equal(meter.frame(1500), undefined);
  assert.deepEqual(meter.frame(2000), { framesPerSecond: 2, slowestMs: 500 });
});
