/**
 * The comparison of two traces (#33): one planted change at a time, found at its tick and
 * quantity. These need no build of the engine.
 */
import assert from 'node:assert/strict';
import { test } from 'node:test';

import { describeDifference, firstDifference } from './compare.ts';
import type { Trace } from './compare.ts';

const FIELDS = ['time', 'north', 'rotor_speed_0'] as const;
const WIDTH = FIELDS.length + 1;
const TICKS = 50;

/** The 64 bits of `value`. */
function bitsOf(value: number): bigint {
  const view = new DataView(new ArrayBuffer(8));
  view.setFloat64(0, value);
  return view.getBigUint64(0);
}

/** A made-up flight of `TICKS` ticks. */
function flight(): Trace {
  const rows = Array.from({ length: TICKS + 1 }, (_, tick) => [
    BigInt(tick) * 0x9e3779b97fn,
    bitsOf(tick / 1000),
    bitsOf(1.5),
    bitsOf(800 + tick),
  ]);
  return BigUint64Array.from(rows.flat());
}

/** `flight()` with the last bit of entry `column` of each row in `ticks` flipped. */
function changed(column: number, ticks: readonly number[]): Trace {
  const trace = flight();
  for (const tick of ticks) {
    const place = tick * WIDTH + column;
    trace[place] = (trace[place] ?? 0n) ^ 1n;
  }
  return trace;
}

function report(native: Trace, browser: Trace): string | undefined {
  const difference = firstDifference(native, browser, FIELDS);
  return difference === undefined ? undefined : describeDifference(difference);
}

void test('equal traces have no difference', () => {
  assert.equal(firstDifference(flight(), flight(), FIELDS), undefined);
});

void test('a change in the last bit of a field is found at its tick, in every place', () => {
  for (const tick of [0, 1, 37, TICKS]) {
    for (const [place, field] of FIELDS.entries()) {
      const difference = firstDifference(flight(), changed(place + 1, [tick]), FIELDS);
      assert.ok(difference?.kind === 'state');
      assert.equal(difference.field?.tick, tick);
      assert.equal(difference.field.field, field);
      assert.equal(difference.fingerprint, undefined);
    }
  }
  assert.equal(
    report(flight(), changed(2, [37, 38])),
    'tick 37: north is 1.5 natively and 1.5000000000000002 in WebAssembly',
  );
});

void test('a field is reported rather than the fingerprint that changes with it', () => {
  const browser = changed(3, [12, 13]);
  for (const tick of [12, 13]) {
    browser[tick * WIDTH] = 0n;
  }
  assert.equal(
    report(flight(), browser),
    'tick 12: rotor_speed_0 is 812 natively and 812.0000000000001 in WebAssembly',
  );
});

void test('a change only the fingerprint sees is reported, with the first field to follow', () => {
  const native = flight();
  native[20 * WIDTH] = 0xabcn;
  const browser = native.slice();
  browser[20 * WIDTH] = 0xabdn;
  const hidden =
    'tick 20: the fingerprint is 0000000000000abc natively and 0000000000000abd in WebAssembly, ' +
    'in state that is not a field';
  assert.equal(report(native, browser), `${hidden}; no field differs later`);
  browser[23 * WIDTH + 2] = bitsOf(-0);
  assert.equal(
    report(native, browser),
    `${hidden}; the first field to follow is at tick 23: north is 1.5 natively and -0 in WebAssembly`,
  );
});

void test('0 and −0 differ', () => {
  const browser = flight();
  browser[1] = bitsOf(-0);
  assert.equal(report(flight(), browser), 'tick 0: time is 0 natively and -0 in WebAssembly');
});

void test('a flight that is shorter or longer is a difference, after any change in it', () => {
  const short = flight().slice(0, 40 * WIDTH);
  assert.equal(report(flight(), short), 'the flight lasts 50 ticks natively and 39 in WebAssembly');
  assert.equal(report(short, flight()), 'the flight lasts 39 ticks natively and 50 in WebAssembly');
  const shortAndChanged = changed(1, [5]).slice(0, 40 * WIDTH);
  assert.match(report(flight(), shortAndChanged) ?? '', /^tick 5: time is /);
});
