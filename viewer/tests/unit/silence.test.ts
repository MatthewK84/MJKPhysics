/** Noticing that a flight is not heard from (#42). */
import assert from 'node:assert/strict';
import { test } from 'node:test';

import { SilenceMeter } from '../../src/silence.ts';

/** What the meter says at each of `times`. */
function ages(meter: SilenceMeter, times: readonly number[]): readonly (number | undefined)[] {
  return times.map((time) => meter.frame(time));
}

/** Frames `everyMs` apart, after `fromMs` and up to `toMs`. */
function frames(fromMs: number, toMs: number, everyMs: number): readonly number[] {
  const count = Math.floor((toMs - fromMs) / everyMs);
  return Array.from({ length: count }, (_, index) => fromMs + (index + 1) * everyMs);
}

void test('a second without news is told, with its age, until there is news', () => {
  const meter = new SilenceMeter();
  meter.heard(500, true);
  const silent = ages(meter, frames(500, 1480, 20));
  assert.ok(silent.every((age) => age === undefined));
  assert.deepEqual(ages(meter, [1500, 1520, 1700]), [1000, 1020, 1200]);
  meter.heard(1710, true);
  assert.deepEqual(ages(meter, [1720, 2700, 2710]), [undefined, undefined, undefined]);
});

void test('a flight that stands still or is over is not waited for', () => {
  const meter = new SilenceMeter();
  assert.deepEqual(ages(meter, [0, 5000]), [undefined, undefined]);
  meter.heard(5000, true);
  meter.heard(5100, false);
  assert.ok(ages(meter, frames(5100, 9000, 100)).every((age) => age === undefined));
});

void test('one long frame is not silence, but four in a row are', () => {
  const meter = new SilenceMeter();
  meter.heard(0, true);
  assert.deepEqual(ages(meter, [60_000, 62_000, 64_000]), [undefined, undefined, undefined]);
  assert.equal(meter.frame(66_000), 66_000);
});

void test('a frame that began before the news came does not count against it', () => {
  const meter = new SilenceMeter();
  meter.heard(1000, true);
  assert.equal(meter.frame(990), undefined);
  const silent = ages(meter, frames(1000, 1980, 20));
  assert.ok(silent.every((age) => age === undefined));
  assert.equal(meter.frame(2000), 1000);
});
