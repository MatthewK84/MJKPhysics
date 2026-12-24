/** The rows of a flight, kept and found by their time (#40). */
import assert from 'node:assert/strict';
import { test } from 'node:test';

import { History } from '../../src/time/history.ts';

/** A history of 100 ms with a row at each of `times`: the time in seconds, and the time again. */
function historyOf(...times: readonly number[]): History {
  const history = new History(100, 2, 0);
  history.add(Float64Array.from(times.flatMap((ms) => [ms / 1000, ms])));
  return history;
}

void test("there is room for one row in every 8 ms, and the scenario's last", () => {
  assert.equal(new History(100, 2, 0).slots, 13);
  assert.equal(new History(60_000, 2, 0).slots, 7501);
  assert.equal(historyOf(0, 100).before(100)?.[1], 100);
});

void test('a row is found from the moments around it', () => {
  const history = historyOf(0, 8, 13, 40);
  assert.equal(history.before(12)?.[1], 0, 'the row at 13 has replaced the one at 8');
  assert.equal(history.after(12)?.[1], 13);
  assert.equal(history.before(13)?.[1], 13);
  assert.equal(history.after(13)?.[1], 13);
  assert.equal(history.before(39)?.[1], 13, 'over the gap');
  assert.equal(history.after(14)?.[1], 40);
  assert.equal(history.after(41), undefined);
  assert.equal(history.row(1)?.[1], 13);
  assert.equal(history.row(2), undefined);
});

void test('before the first row there is the first, and in an empty history nothing', () => {
  assert.equal(historyOf(40).before(10)?.[1], 40);
  assert.equal(historyOf().before(10), undefined);
  assert.equal(historyOf().after(10), undefined);
});

void test('a cut keeps the row at that moment and forgets the later ones', () => {
  const at = historyOf(0, 8, 16, 24);
  at.cut(16);
  assert.equal(at.after(16)?.[1], 16);
  assert.equal(at.after(17), undefined);
  const between = historyOf(0, 8, 20, 24);
  between.cut(18);
  assert.equal(between.before(100)?.[1], 8);
});
