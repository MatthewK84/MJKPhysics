/** The air near the ground, the rotors' wash, and the squares of grass (#63). */
import assert from 'node:assert/strict';
import { test } from 'node:test';

import { NO_WASH, inducedMS, washOf, washSpeed } from '../../src/downwash/wash.ts';
import type { Rotors } from '../../src/downwash/wash.ts';
import { MOST_GUSTS, STILL_AIR, airAt, flowOf, gustShare } from '../../src/plants/flow.ts';
import type { AirNow, Gust, Wind } from '../../src/plants/flow.ts';
import { TIERS, qualityOf } from '../../src/quality/tiers.ts';
import { lastLevelAround, split } from '../../src/terrain/levels.ts';

function near(found: number, expected: number, within: number): void {
  assert.ok(Math.abs(found - expected) <= within, `${String(found)}, not ${String(expected)}`);
}

/** An aircraft of 2 kg on four propellers of 25 cm, hovering 2 m up. */
const HOVER: Rotors = {
  at: [3, -2],
  heightM: 2,
  pushN: 19.6,
  areaM2: 4 * Math.PI * 0.127 ** 2,
  pastMS: [0, 0],
};

void test('the wash is that of the published wall jet', () => {
  const wash = washOf(HOVER);
  assert.deepEqual(wash.at, HOVER.at);
  const root = Math.sqrt(HOVER.pushN / 1.225);
  for (const awayM of [1, 2, 8]) {
    const published = ((1.32 * root) / HOVER.heightM) * (awayM / HOVER.heightM) ** -1.1;
    near(washSpeed(wash, awayM), published, 1e-12);
  }
  assert.equal(washSpeed(wash, 0), 0);
  near(washSpeed(wash, wash.peakM), wash.peakMS, 1e-12);
  assert.ok(washSpeed(wash, wash.peakM / 2) < wash.peakMS);
});

void test('near the ground the fastest air is as fast as measured below helicopters', () => {
  // Up to twice the air's speed through the rotor, 1.7 to 1.8 radii from the middle.
  const radius = Math.sqrt(HOVER.areaM2 / Math.PI);
  const through = inducedMS(HOVER.pushN, HOVER.areaM2);
  for (const radii of [0.5, 1, 2]) {
    const { peakM, peakMS } = washOf({ ...HOVER, heightM: radii * radius });
    near(peakM, 1.75 * radius, 1e-12);
    assert.ok(peakMS > 1.6 * through && peakMS < 2.05 * through, String(peakMS / through));
  }
});

void test('rotors that push nothing down move no air', () => {
  assert.equal(washOf({ ...HOVER, pushN: 0 }), NO_WASH);
  assert.equal(washOf({ ...HOVER, pushN: Number.NaN }), NO_WASH);
  assert.equal(washOf({ ...HOVER, areaM2: 0 }), NO_WASH);
  assert.equal(washSpeed(NO_WASH, 3), 0);
});

void test('the wind carries the wash along, the more the higher the rotors are', () => {
  const [low, high] = [2, 10].map((heightM) => washOf({ ...HOVER, heightM, pastMS: [0, 4] }));
  assert.ok(low !== undefined && high !== undefined);
  assert.equal(low.at[0], HOVER.at[0]);
  const [lowM, highM] = [low.at[1] - HOVER.at[1], high.at[1] - HOVER.at[1]];
  // The jet leaves at twice the speed through the rotors, so it falls 2 m in a fifth of a second or so.
  assert.ok(lowM > 0.6 && lowM < 1, String(lowM));
  assert.ok(highM > 5 * lowM);
  assert.ok(low.peakMS < washOf(HOVER).peakMS);
});

const PULSE: Gust = { startS: 10, peakMS: [0, 5], lengthM: 20, falls: true };
const WIND: Wind = { steadyMS: [0, 8], gusts: [PULSE] };

/** The air in `WIND` for an aircraft that hovers at the start. */
function hovering(timeS: number): AirNow {
  return { timeS, at: [0, 0], crossedM: [Math.max(timeS - PULSE.startS, 0) * 8] };
}

void test('a gust rises and falls as the engine has it', () => {
  const step = { ...PULSE, falls: false };
  for (const [crossedM, falling, staying] of [
    [-5, 0, 0],
    [10, 0.5, 0.5],
    [20, 1, 1],
    [30, 0.5, 1],
    [50, 0, 1],
  ] as const) {
    near(gustShare(PULSE, crossedM), falling, 1e-12);
    near(gustShare(step, crossedM), staying, 1e-12);
  }
});

void test('a gust passes over the ground at the speed of the wind', () => {
  // Its peak is at the aircraft 2.5 s after its start, and each 8 m downwind a second later.
  for (const [eastM, timeS] of [
    [0, 12.5],
    [-40, 7.5],
    [40, 17.5],
  ] as const) {
    const east = (atS: number): number =>
      airAt(flowOf(WIND, hovering(atS), NO_WASH), [7, eastM])[1];
    near(east(timeS), 13, 1e-9);
    near(east(timeS - 1.25), 10.5, 1e-9);
    near(east(timeS + 1.25), 10.5, 1e-9);
    near(east(timeS - 3), 8, 1e-9);
  }
});

void test('without a wind a gust passes as slowly as the engine has it', () => {
  const calm: Wind = { steadyMS: [0, 0], gusts: [{ ...PULSE, peakMS: [3, 0] }] };
  const before = flowOf(calm, { timeS: 4, at: [0, 0], crossedM: [0] }, NO_WASH);
  assert.deepEqual(before.along, [1, 0]);
  assert.equal(before.gusts[0]?.crossedM, -6);
  assert.deepEqual(flowOf(STILL_AIR, hovering(1), NO_WASH).along, [1, 0]);
  const many = { ...calm, gusts: Array.from({ length: 9 }, () => PULSE) };
  assert.equal(flowOf(many, hovering(1), NO_WASH).gusts.length, MOST_GUSTS);
});

void test('the wash blows away from below the rotors on every side', () => {
  const wash = washOf(HOVER);
  const flow = flowOf(STILL_AIR, hovering(0), wash);
  const speed = washSpeed(wash, 2);
  near(airAt(flow, [5, -2])[0], speed, 1e-12);
  near(airAt(flow, [1, -2])[0], -speed, 1e-12);
  near(airAt(flow, [3, 0])[1], speed, 1e-12);
  assert.deepEqual(airAt(flow, HOVER.at), [0, 0]);
});

void test('squares of grass cover the ground around the camera once, wherever it is', () => {
  const plan = { side: 32, reach: 100, levels: 3 };
  for (const eye of [
    { row: 0, column: 0, above: 20 },
    { row: -123456.7, column: 98765.4, above: 80 },
  ]) {
    const squares = split(plan, lastLevelAround(plan, eye), eye, () => true);
    for (const [up, right] of [
      [0, 0],
      [60, -30],
      [-250, 100],
      [0, 380],
    ] as const) {
      const [row, column] = [eye.row + up, eye.column + right];
      const over = squares.filter((square) => {
        const width = plan.side * 2 ** square.level;
        const inside = (at: number, from: number): boolean => at >= from && at < from + width;
        return inside(row, square.row) && inside(column, square.column);
      });
      assert.equal(over.length, 1, `${String(up)}, ${String(right)}`);
    }
  }
  // From high up no grass is near.
  assert.equal(lastLevelAround(plan, { row: 0, column: 0, above: 401 }).length, 0);
});

void test('each level of quality has at least as much grass as the one below', () => {
  const blades = TIERS.map((tier) => {
    const { grass } = qualityOf(tier);
    return grass === undefined ? 0 : grass.reach ** 2 * grass.levels;
  });
  assert.deepEqual(
    blades,
    blades.toSorted((one, other) => one - other),
  );
  assert.equal(blades[0], 0);
});
