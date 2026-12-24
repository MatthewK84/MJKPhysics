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
    shutterS: undefined,
    readoutS: 0,
    camera: 'chase',
    mounted: { tiltDeg: 10, lens: 'ordinary' },
    instruments: true,
  });
});

void test('every option is read', () => {
  assert.deepEqual(
    readOptions(
      '?scenario=hover&graphics=webgl2&light=noon&at=12.5&shutter=500&readout=16&camera=fpv&tilt=-5&lens=fisheye&instruments=off',
    ),
    {
      scenario: 'hover',
      forceWebGl2: true,
      light: 'noon',
      pauseAtS: 12.5,
      shutterS: 1 / 500,
      readoutS: 0.016,
      camera: 'fpv',
      mounted: { tiltDeg: -5, lens: 'fisheye' },
      instruments: false,
    },
  );
});

void test('a moment that is not a time is refused', () => {
  for (const at of ['', 'soon', '-1', 'Infinity']) {
    assert.throws(() => readOptions(`?at=${at}`), /"at" must be a number of seconds from 0/);
  }
});

void test('a shutter or readout that no camera has is refused', () => {
  for (const shutter of ['', 'fast', '0', '0.5', '-500', 'Infinity']) {
    assert.throws(() => readOptions(`?shutter=${shutter}`), /"shutter" must be a number from 1/);
  }
  for (const readout of ['', 'slow', '-1', '101', 'Infinity']) {
    assert.throws(() => readOptions(`?readout=${readout}`), /"readout" must be .* from 0 to 100/);
  }
});

void test('a camera, tilt or lens that is not there is refused', () => {
  assert.throws(() => readOptions('?camera=drone'), /no camera called "drone"/);
  assert.throws(() => readOptions('?lens=zoom'), /"lens" must be ordinary or fisheye/);
  for (const tilt of ['', 'up', '91', '-91', 'Infinity']) {
    assert.throws(() => readOptions(`?tilt=${tilt}`), /"tilt" must be .* from -90 to 90/);
  }
});
