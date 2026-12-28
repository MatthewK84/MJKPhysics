/** The sound of rotors (#69): its tones against the speeds simulated, its levels, distance and Doppler shift. */
import assert from 'node:assert/strict';
import { test } from 'node:test';

import { NO_AIR } from '../../src/interpolate.ts';
import type { Pose } from '../../src/interpolate.ts';
import { carriersOf, gainFor, momentOf } from '../../src/sound/listener.ts';
import { Mix } from '../../src/sound/mix.ts';
import type { Moment } from '../../src/sound/mix.ts';
import {
  POLE_PAIRS,
  SILENT,
  SOUND_MS,
  bessel,
  gutinPa,
  levelsOf,
  unevenPa,
} from '../../src/sound/tones.ts';
import type { Heard } from '../../src/sound/tones.ts';
import type { AirframeShape } from '../../src/airframe/shape.ts';
import { spectrumOf, strongest } from './spectrum.ts';

const RATE = 48_000;
/** A second and a third. */
const LENGTH = 2 ** 16;

function near(own: number, other: number, within: number, what: string): void {
  assert.ok(Math.abs(own - other) <= within, `${what}: ${String(own)}, not ${String(other)}`);
}

/** An X500's rotor, more or less. */
const ROTOR: Heard = { radiusM: 0.127, blades: 2, speedRadS: 520, thrustN: 5, ahead: 0.5 };

/** `seconds` of what is heard of moments that come 60 times a second. */
function heard(seconds: number, momentAt: (timeS: number) => Moment): Float64Array {
  const mix = new Mix(RATE);
  const each = RATE / 60;
  return Float64Array.from({ length: Math.round(seconds * RATE) }, (_, index) => {
    if (index % each === 0) {
      mix.toward(momentAt(index / RATE));
    }
    return mix.next();
  });
}

function rotorAt(distanceM: number, speedRadS = ROTOR.speedRadS): Moment['rotors'][number] {
  const levels = levelsOf({ ...ROTOR, speedRadS });
  return { shaftHz: speedRadS / (2 * Math.PI), blades: ROTOR.blades, levels, distanceM };
}

void test('the Bessel functions are those of the tables', () => {
  // Abramowitz and Stegun, Tables 9.1 and 9.2.
  for (const [order, x, value] of [
    [0, 1, 0.7651976866],
    [2, 1, 0.1149034849],
    [2, 5, 0.0465651163],
    [4, 2, 0.0339957198],
    [8, 8, 0.2234549864],
  ] as const) {
    near(bessel(order, x), value, 1e-9, `J${String(order)}(${String(x)})`);
  }
});

void test('a rotor sounds at the frequency at which its blades pass, and at its multiples', () => {
  const sound = heard(2, () => ({ rotors: [rotorAt(2)], gain: 0.05 }));
  const spectrum = spectrumOf(sound.subarray(sound.length - LENGTH), RATE);
  const first = (2 * 520) / (2 * Math.PI);
  for (const tone of [1, 2, 3, 4]) {
    const { hz } = strongest(spectrum, (tone - 0.3) * first, (tone + 0.3) * first);
    near(hz, tone * first, 0.1, `tone ${String(tone)}`);
  }
  const motor = (POLE_PAIRS * 520) / (2 * Math.PI);
  near(strongest(spectrum, motor - 40, motor + 40).hz, motor, 0.1, 'motor');
});

void test('four rotors at four speeds are heard as four', () => {
  const speeds = [500, 512, 529, 540];
  const rotors = speeds.map((speed) => rotorAt(3, speed));
  const sound = heard(2, () => ({ rotors, gain: 0.05 }));
  const spectrum = spectrumOf(sound.subarray(sound.length - LENGTH), RATE);
  for (const speed of speeds) {
    near(
      strongest(spectrum, speed / Math.PI - 1.5, speed / Math.PI + 1.5).hz,
      speed / Math.PI,
      0.1,
      'rotor',
    );
  }
});

void test('the pressure is that of the levels, and falls as the distance grows', () => {
  const first = ROTOR.speedRadS / Math.PI;
  for (const distanceM of [1, 4, 40]) {
    const gain = 0.01;
    const sound = heard(2, () => ({ rotors: [rotorAt(distanceM)], gain }));
    const spectrum = spectrumOf(sound.subarray(sound.length - LENGTH), RATE);
    const { peak } = strongest(spectrum, first - 5, first + 5);
    const [level = 0] = levelsOf(ROTOR).tones;
    near((peak * distanceM) / gain / level, 1, 0.02, `${String(distanceM)} m`);
  }
});

void test('sound takes its time, and another camera is not a whistle', () => {
  const late = heard(0.5, () => ({ rotors: [rotorAt(68.06)], gain: 1 }));
  const begins = late.findIndex((sample) => Math.abs(sample) > 1e-4);
  near(begins / RATE, 0.2, 0.003, 'delay');
  const jump = heard(1, (timeS) => ({ rotors: [rotorAt(timeS < 0.5 ? 3 : 30)], gain: 0.02 }));
  const steps = jump.map((own, index) => Math.abs(own - (jump[index - 1] ?? 0)));
  assert.ok(Math.max(...steps.subarray(RATE / 2)) <= Math.max(...steps.subarray(0, RATE / 2)));
});

void test('levels follow the thrust and the speed, and a rotor that stands is silent', () => {
  // Worked out by hand: the drag's part is 6.447 N, and J2(0.2689) is 0.008984.
  near(gutinPa(ROTOR, 1), 0.4864 * (6.447 - 2.5) * 0.008984, 1e-5, 'steady');
  near(unevenPa(ROTOR, 1), (1040 * 0.25 * 0.5) / (4 * Math.PI * SOUND_MS), 1e-9, 'uneven');
  const loud = (rotor: Heard): number => Math.hypot(...levelsOf(rotor).tones);
  assert.ok(loud({ ...ROTOR, thrustN: 10 }) > 1.9 * loud(ROTOR));
  assert.ok(loud({ ...ROTOR, speedRadS: 700 }) > 1.2 * loud(ROTOR));
  assert.deepEqual(levelsOf({ ...ROTOR, speedRadS: 0 }), SILENT);
  assert.deepEqual(levelsOf({ ...ROTOR, thrustN: Number.NaN }), SILENT);
});

/** A vehicle of `scale` times 1 kg and 0.5 m. */
function vehicle(scale: number): AirframeShape {
  return {
    wings: [],
    surfaces: [],
    fuselages: [],
    frameMaterial: 'plastic',
    body: { center: [0, 0, 0], size: [0.1, 0.1, 0.1] },
    armWidthM: 0.01,
    motorDiameterM: 0.01,
    motorHeightM: 0.01,
    reference: [0, 0, 0],
    massKg: scale ** 3,
    propellers: [
      {
        radiusM: 0.1 * scale,
        blades: 3,
        stations: [],
        section: [],
        rotors: [
          { index: 1, hub: [-0.2 * scale, 0, 0], axis: [0, 0, -1], spin: 'cw' },
          { index: 0, hub: [0.2 * scale, 0, 0], axis: [0, 0, -1], spin: 'ccw' },
        ],
      },
    ],
  };
}

void test('the ear hears each rotor from where it is, in its order, and as fast as the flight goes', () => {
  const carriers = carriersOf(vehicle(1));
  const pose: Pose = {
    timeS: 0,
    position: [10, 0, -5],
    // A quarter turn to the right: the front rotor is to the east.
    attitude: [Math.SQRT1_2, 0, 0, Math.SQRT1_2],
    rotors: [
      { angleRad: 0, speedRadS: 300 },
      { angleRad: 0, speedRadS: 400, isBare: true },
    ],
    surfaces: [],
    loose: { parts: [] },
    air: { ...NO_AIR, thrustsN: [5, 5] },
  };
  const { rotors, gain } = momentOf(carriers, 0.3, { pose, ear: [10, 4, -5], rate: 0.5 });
  assert.equal(gain, 0.3);
  const [front, back] = rotors;
  near(front?.distanceM ?? 0, 3.8, 1e-12, 'front');
  near(back?.distanceM ?? 0, 4.2, 1e-12, 'back');
  near(front?.shaftHz ?? 0, (300 * 0.5) / (2 * Math.PI), 1e-12, 'shaft');
  // Its propeller has come off.
  assert.deepEqual([back?.shaftHz, back?.levels], [0, SILENT]);
  assert.equal(momentOf(carriers, 0.3, { pose, ear: [0, 0, 0], rate: 0 }).gain, 0);
});

void test('a large and a small aircraft are as loud from as many spans away', () => {
  const [large, small] = [vehicle(1), vehicle(0.25)].map((shape) => {
    const [thrustN, radiusM] = [(shape.massKg * 9.8) / 2, 0.1 * shape.massKg ** (1 / 3)];
    const speedRadS = (0.18 * SOUND_MS) / radiusM;
    const { tones } = levelsOf({ radiusM, blades: 3, thrustN, speedRadS, ahead: 0.5 });
    return (Math.hypot(...tones) * gainFor(shape)) / radiusM;
  });
  near((large ?? 0) / (small ?? 1), 1, 0.05, 'loudness');
});

void test('an aircraft that comes closer sounds higher, and one that flies away lower', () => {
  const carriers = carriersOf(vehicle(1));
  for (const speed of [-40, 40]) {
    const momentAt = (timeS: number): Moment => {
      const pose: Pose = {
        timeS,
        position: [120 + speed * timeS, 0, -5],
        attitude: [1, 0, 0, 0],
        rotors: [
          { angleRad: 0, speedRadS: 500 },
          { angleRad: 0, speedRadS: 0 },
        ],
        surfaces: [],
        loose: { parts: [] },
        air: { ...NO_AIR, velocityMS: [speed, 0, 0], thrustsN: [5, 0] },
      };
      return momentOf(carriers, 1, { pose, ear: [0, 0, -5], rate: 1 });
    };
    const sound = heard(2, momentAt);
    const spectrum = spectrumOf(sound.subarray(sound.length - LENGTH), RATE);
    const first = (3 * 500) / (2 * Math.PI);
    const { hz } = strongest(spectrum, 0.8 * first, 1.2 * first);
    // The aircraft moves, and not the air or the ear.
    near(hz, first / (1 + speed / SOUND_MS), 0.2, `${String(speed)} m/s`);
  }
});
