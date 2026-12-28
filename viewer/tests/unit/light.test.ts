/** Daylight, exposure and shadow distances, against values worked out apart from the code (#35). */
import assert from 'node:assert/strict';
import { test } from 'node:test';

import {
  exposure,
  exposureValue,
  farBlur,
  focalLengthMm,
  withAperture,
  withShutter,
} from '../../src/light/camera.ts';
import { cascadeShares } from '../../src/light/cascades.ts';
import { HOURS, cameraFor, clock, hourOf, sunAt } from '../../src/light/time-of-day.ts';
import { Air, ClearSky } from '../../src/sky/clear-sky.ts';
import { SHARP, takenBy } from '../../src/picture/taken.ts';
import { luminance } from '../../src/sky/color.ts';

function sine(deg: number): number {
  return Math.sin((deg * Math.PI) / 180);
}

function near(actual: number, expected: number, within: number): void {
  assert.ok(Math.abs(actual - expected) <= within, `${String(actual)} is not ${String(expected)}`);
}

void test('exposure follows the camera: one stop less light is half the brightness', () => {
  near(exposureValue({ aperture: 1, shutterS: 1, iso: 100 }), 0, 1e-12);
  near(exposureValue({ aperture: 16, shutterS: 1 / 128, iso: 100 }), 15, 1e-12);
  const wide = { aperture: 8, shutterS: 1 / 100, iso: 100 };
  near(exposure({ ...wide, iso: 200 }) / exposure(wide), 2, 1e-12);
  near(exposure(wide) / exposure({ ...wide, shutterS: 1 / 200 }), 2, 1e-12);
  near(exposure({ aperture: 1, shutterS: 1, iso: 100 }), 1000 / 1.2, 1e-9);
  assert.throws(() => exposure({ ...wide, shutterS: 0 }), RangeError);
  const short = withShutter(wide, 1 / 2000);
  assert.equal(short.shutterS, 1 / 2000);
  near(exposure(short) / exposure(wide), 1, 1e-12);
});

void test('the sun is where an almanac has it over Boulder on April 16', () => {
  const noon = sunAt(12);
  near(noon.altitudeDeg, 60, 1e-9);
  near(noon.azimuthDeg, 180, 1e-9);
  // The day is 2 acos(-tan 40° tan 10°) / 15° = 13.14 h long, and the sun sets north of west.
  const sunset = sunAt(12 + 13.135 / 2);
  near(sunset.altitudeDeg, 0, 0.02);
  near(sunset.azimuthDeg, 360 - (Math.acos(sine(10) / sine(50)) * 180) / Math.PI, 0.02);
  // Morning and evening mirror each other.
  near(sunAt(8).altitudeDeg, sunAt(16).altitudeDeg, 1e-9);
  near(sunAt(8).azimuthDeg, 360 - sunAt(16).azimuthDeg, 1e-9);
  for (const hour of [HOURS.first, HOURS.last]) {
    assert.ok(sunAt(hour).altitudeDeg > 1, 'the sky needs the sun 1° up');
  }
});

void test('a time of day is a name or what a clock shows', () => {
  assert.deepEqual(['noon', 'evening', '6:30', '17:45'].map(hourOf), [12, 17.5, 6.5, 17.75]);
  assert.deepEqual([12, 6.5, 17.75, HOURS.last].map(clock), ['12:00', '06:30', '17:45', '18:15']);
  for (const text of ['midnight', '23:00', '5:44', '12:60', '12', '']) {
    assert.throws(() => hourOf(text), /noon, afternoon, evening, sunset, or a time from 05:45 to/);
  }
});

void test('the camera shows a gray card as the same gray at any time of day', () => {
  const air = new Air();
  for (const hour of [12, 15.5, 17.5, HOURS.last]) {
    const { groundKlx } = new ClearSky(air, sunAt(hour).altitudeDeg);
    const camera = cameraFor(groundKlx);
    const card = ((0.18 * luminance(groundKlx)) / Math.PI) * exposure(camera);
    near(card, 0.236, 0.001);
    assert.ok(camera.aperture >= 4 && camera.iso >= 99.9, clock(hour));
  }
});

void test('the shadow maps end one after another, at the farthest shadow', () => {
  const ends = [8, 40, 300];
  assert.deepEqual(cascadeShares(ends, 300), [8 / 300, 40 / 300, 1]);
  assert.deepEqual(cascadeShares(ends, 20), [0.4, 1, 1]);
});

void test('a wide lens opening blurs what is far away, at the same brightness', () => {
  const usual = { aperture: 8, shutterS: 1 / 500, iso: 100 };
  const open = withAperture(usual, 2);
  near(exposure(open) / exposure(usual), 1, 1e-12);
  // The angle of a 50 mm lens on 24 mm of film.
  near(focalLengthMm(26.991), 50, 1e-3);
  // 50 mm at f/2 is 25 mm of glass: focused on 5 m, a star's disk is 50 / 4950 of that on the film.
  near(farBlur({ ...open, focusM: 5 }, 26.991), (25 * (50 / 4950)) / 24, 1e-5);
  near(
    farBlur({ ...usual, focusM: 5 }, 26.991) * 4,
    farBlur({ ...open, focusM: 5 }, 26.991),
    1e-12,
  );
  // Closer than a lens can focus there is still a number.
  assert.ok(Number.isFinite(farBlur({ ...open, focusM: 0 }, 26.991)));
});

void test('what a picture is taken with follows from the camera and the time since the last one', () => {
  const camera = { aperture: 4, shutterS: 0.002, iso: 100, focusM: 3 };
  const lens = { fovDeg: 45, isTiny: false };
  const usual = takenBy(camera, lens, 1 / 60);
  near(usual.motionShare, 0.12, 1e-12);
  assert.equal(usual.focusM, 3);
  assert.equal(usual.farBlur, farBlur(camera, 45));
  // A flight that stands still, goes back or jumps has no motion to smear.
  for (const sinceS of [0, -0.02, 0.3]) {
    assert.equal(takenBy(camera, lens, sinceS).motionShare, 0);
  }
  assert.equal(takenBy(camera, { ...lens, isTiny: true }, 1 / 60).farBlur, 0);
  assert.equal(SHARP.motionShare + SHARP.farBlur, 0);
});
