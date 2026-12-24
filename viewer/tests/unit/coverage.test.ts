/** How much of the time a turning blade covers a point (#37). */
import assert from 'node:assert/strict';
import { test } from 'node:test';

import {
  bladeSpacing,
  bladeWidth,
  blurShare,
  diskCoverage,
  smearCoverage,
  sweepOf,
} from '../../src/airframe/coverage.ts';
import type { Blades } from '../../src/airframe/coverage.ts';

const STATIONS = [
  { radiusRatio: 0.15, chordRatio: 0.18, twistRad: 0.5 },
  { radiusRatio: 0.5, chordRatio: 0.24, twistRad: 0.25 },
  { radiusRatio: 1, chordRatio: 0.08, twistRad: 0.12 },
];
const PROPELLERS: readonly Blades[] = [2, 3, 5].map((blades) => ({
  radiusM: 0.127,
  blades,
  stations: STATIONS,
}));
const RADII = [0.2, 0.35, 0.5, 0.75, 0.98];
const AHEAD = [-3, -1.2, -0.3, -0.02, 0, 0.05, 0.4, 1.5, 2.9];

function near(actual: number, expected: number, within: number, what: string): void {
  assert.ok(
    Math.abs(actual - expected) <= within,
    `${what}: ${String(actual)}, not ${String(expected)}`,
  );
}

/** Counts, over many moments, how often some blade is over the point. */
function counted(propeller: Blades, atM: number, aheadRad: number, sweepRad: number): number {
  const moments = 20_000;
  const width = bladeWidth(propeller, atM) / atM;
  const spacing = bladeSpacing(propeller);
  let covered = 0;
  for (let moment = 0; moment < moments; moment += 1) {
    const turned = ((moment + 0.5) / moments - 0.5) * sweepRad;
    // Behind the leading edge of the last blade to pass, a quarter chord ahead of its line.
    const behind = turned + 0.25 * width - aheadRad;
    covered += behind - spacing * Math.floor(behind / spacing) < width ? 1 : 0;
  }
  return covered / moments;
}

void test('the smear is the average over time of blades passing', () => {
  const cases = PROPELLERS.flatMap((propeller) =>
    RADII.flatMap((ratio) => AHEAD.map((ahead) => ({ propeller, ratio, ahead }))),
  );
  for (const { propeller, ratio, ahead } of cases) {
    const atM = ratio * propeller.radiusM;
    for (const share of [0.02, 0.3, 0.77, 1]) {
      const sweep = share * bladeSpacing(propeller);
      const drawn = smearCoverage(propeller, atM, ahead, sweep);
      const what = `${String(propeller.blades)} blades, ${String([ratio, ahead, share])}`;
      near(drawn, counted(propeller, atM, ahead, sweep), 2e-4, what);
    }
  }
});

void test('the disk is N c cos(twist) / (2 pi r), the average over whole turns', () => {
  for (const propeller of PROPELLERS) {
    const { radiusM, blades } = propeller;
    for (const { radiusRatio, chordRatio, twistRad } of STATIONS) {
      const expected = (blades * chordRatio * Math.cos(twistRad)) / (2 * Math.PI * radiusRatio);
      near(diskCoverage(propeller, radiusRatio * radiusM), expected, 1e-12, 'at a station');
    }
    const atM = 0.6 * radiusM;
    const turns = counted(propeller, atM, 0.3, 4 * Math.PI);
    near(diskCoverage(propeller, atM), turns, 5e-4, 'two turns');
  }
});

void test('at one blade spacing the smear is the disk, everywhere', () => {
  for (const propeller of PROPELLERS) {
    for (const ratio of RADII) {
      const atM = ratio * propeller.radiusM;
      for (const ahead of AHEAD) {
        const spacing = bladeSpacing(propeller);
        const disk = diskCoverage(propeller, atM);
        near(smearCoverage(propeller, atM, ahead, spacing), disk, 1e-12, 'at the spacing');
        near(smearCoverage(propeller, atM, ahead, 7 * spacing), disk, 1e-12, 'past it');
      }
    }
  }
});

void test('a small change of speed is a small change of the smear', () => {
  const [propeller] = PROPELLERS;
  assert.ok(propeller !== undefined);
  const atM = 0.75 * propeller.radiusM;
  const step = 0.01;
  // From where the blur starts to show to well past one blade spacing.
  for (let sweep = 0.1; sweep < 4; sweep += step) {
    for (const ahead of AHEAD) {
      const change =
        smearCoverage(propeller, atM, ahead, sweep + step) -
        smearCoverage(propeller, atM, ahead, sweep);
      assert.ok(Math.abs(change) <= step / sweep + 1e-12, `${String(change)} at ${String(sweep)}`);
    }
  }
});

void test('blades give way to the blur once, smoothly, before it is as wide as a blade', () => {
  for (const propeller of PROPELLERS) {
    const atM = 0.75 * propeller.radiusM;
    const width = bladeWidth(propeller, atM) / atM;
    assert.equal(blurShare(propeller, 0), 0);
    assert.equal(blurShare(propeller, 0.25 * width), 0);
    near(blurShare(propeller, 0.625 * width), 0.5, 1e-12, 'halfway');
    assert.equal(blurShare(propeller, width), 1);
    assert.equal(blurShare(propeller, 100), 1);
  }
});

void test('blades have no width past their ends, and cover at most everything', () => {
  const [propeller] = PROPELLERS;
  assert.ok(propeller !== undefined);
  assert.equal(bladeWidth(propeller, 1.001 * propeller.radiusM), 0);
  assert.equal(bladeWidth(propeller, 0.02 * propeller.radiusM), 0);
  const paddles = {
    ...propeller,
    blades: 6,
    stations: STATIONS.map((station) => ({ ...station, chordRatio: 0.6 })),
  };
  assert.equal(diskCoverage(paddles, 0.16 * propeller.radiusM), 1);
  near(smearCoverage(paddles, 0.16 * propeller.radiusM, 0.2, 0.1), 1, 1e-12, 'paddles');
});

void test('a rotor sweeps its speed times the shutter time', () => {
  near(sweepOf(433, 1 / 125), 3.464, 1e-12, 'the example quadrotor in hover');
  assert.equal(sweepOf(-500, 0.002), 1);
});
