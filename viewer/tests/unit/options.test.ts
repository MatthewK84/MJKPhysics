/** What the page's address may ask for. */
import assert from 'node:assert/strict';
import { test } from 'node:test';

import { readOptions } from '../../src/options.ts';

void test('an empty address flies the square in the afternoon', () => {
  assert.deepEqual(readOptions(''), {
    scenario: 'square',
    opened: false,
    seed: undefined,
    forceWebGl2: false,
    weather: { hour: 15.5, fog: 'none', clouds: 'few' },
    pauseAtS: undefined,
    shutterS: undefined,
    readoutS: 0,
    aperture: undefined,
    focusM: undefined,
    camera: 'chase',
    mounted: { tiltDeg: 10, lens: 'ordinary' },
    instruments: true,
    overlays: [],
    tier: undefined,
    isWhole: false,
    left: [],
    timing: false,
    size: undefined,
  });
});

void test('every option is read', () => {
  assert.deepEqual(
    readOptions(
      '?scenario=hover&seed=7&graphics=webgl2&light=6:15&fog=mist&clouds=scattered&at=12.5&shutter=500&readout=16&aperture=2.8&focus=4&without=glare,motion&camera=fpv&tilt=-5&lens=fisheye&instruments=off&quality=low&points=all&timing=on&size=1920x1080',
    ),
    {
      scenario: 'hover',
      opened: false,
      seed: 7n,
      forceWebGl2: true,
      weather: { hour: 6.25, fog: 'mist', clouds: 'scattered' },
      pauseAtS: 12.5,
      shutterS: 1 / 500,
      readoutS: 0.016,
      aperture: 2.8,
      focusM: 4,
      camera: 'fpv',
      mounted: { tiltDeg: -5, lens: 'fisheye' },
      instruments: false,
      overlays: [],
      tier: 'low',
      isWhole: true,
      left: ['glare', 'motion'],
      timing: true,
      size: { width: 1920, height: 1080 },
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

void test('a lens opening or a focus that no lens has is refused', () => {
  for (const aperture of ['', 'wide', '0', '0.9', '33', 'Infinity']) {
    assert.throws(() => readOptions(`?aperture=${aperture}`), /"aperture" must be .* from 1 to 32/);
  }
  for (const focus of ['', 'far', '0', '-2', 'Infinity']) {
    assert.throws(() => readOptions(`?focus=${focus}`), /"focus" must be .* meters from 0.1/);
  }
});

void test('a camera, tilt or lens that is not there is refused', () => {
  assert.throws(() => readOptions('?camera=drone'), /no camera called "drone"/);
  assert.throws(() => readOptions('?lens=zoom'), /"lens" must be ordinary or fisheye/);
  for (const tilt of ['', 'up', '91', '-91', 'Infinity']) {
    assert.throws(() => readOptions(`?tilt=${tilt}`), /"tilt" must be .* from -90 to 90/);
  }
});

void test('overlays are named in the address, and one that is not there is refused', () => {
  assert.deepEqual(readOptions('?overlays=thrust,trails').overlays, ['thrust', 'trails']);
  assert.equal(readOptions('?overlays=all').overlays.length, 14);
  assert.deepEqual(readOptions('').overlays, []);
  for (const overlays of ['', 'wind', 'thrust,', 'Thrust']) {
    assert.throws(() => readOptions(`?overlays=${overlays}`), /"overlays" must be all or some of/);
  }
});

void test('a flight that was opened is asked for as such', () => {
  assert.equal(readOptions('?flight=opened').opened, true);
  assert.throws(() => readOptions('?flight=mine'), /"flight" must be opened/);
});

void test('a seed that is none is refused', () => {
  for (const wrong of ['', '-1', '1.5', '0x10', '18446744073709551616']) {
    assert.throws(() => readOptions(`?seed=${wrong}`), /"seed" must be a whole number from 0/);
  }
});

void test('a quality or a size that is not there is refused', () => {
  assert.throws(
    () => readOptions('?quality=best'),
    /no quality called "best".*low, medium, high, ultra/,
  );
  for (const size of ['', '1920', '1920x', '9x9', '19200x1080', 'x', '1e3x100']) {
    assert.throws(() => readOptions(`?size=${size}`), /"size" must be a width and height/);
  }
  assert.throws(() => readOptions('?timing=yes'), /"timing" must be on or off/);
});
