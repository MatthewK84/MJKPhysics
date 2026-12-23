/** What the page's address may ask for. */
import assert from 'node:assert/strict';
import { test } from 'node:test';

import { readOptions } from '../../src/options.ts';

void test('an empty address flies the square in the afternoon', () => {
  assert.deepEqual(readOptions(''), {
    scenario: 'square',
    forceWebGl2: false,
    light: 'afternoon',
    pauseAtS: undefined,
  });
});

void test('every option is read', () => {
  assert.deepEqual(readOptions('?scenario=hover&graphics=webgl2&light=noon&at=12.5'), {
    scenario: 'hover',
    forceWebGl2: true,
    light: 'noon',
    pauseAtS: 12.5,
  });
});

void test('a moment that is not a time is refused', () => {
  for (const at of ['', 'soon', '-1', 'Infinity']) {
    assert.throws(() => readOptions(`?at=${at}`), /"at" must be a number of seconds from 0/);
  }
});
