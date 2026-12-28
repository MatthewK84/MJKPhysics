/**
 * The sound of a simulated flight (#69): its tones are where the speeds of its rotors put them.
 *
 * Needs `npm run build:wasm`.
 */
import assert from 'node:assert/strict';
import { test } from 'node:test';

import { poseLayout, readPose } from '../src/interpolate.ts';
import { carriersOf, gainFor, momentOf } from '../src/sound/listener.ts';
import { Mix } from '../src/sound/mix.ts';
import { POLE_PAIRS } from '../src/sound/tones.ts';
import { engine, example } from './examples.ts';
import { spectrumOf, strongest } from './unit/spectrum.ts';

const RATE = 48_000;
const LENGTH = 2 ** 16;
/** Ticks of the flight from one moment to the next: 8 ms. */
const TICKS = 8;

for (const [name, fromS] of [
  ['x500-hover.toml', 8],
  ['crazyflie-hover.toml', 2],
  ['fixed-wing/aerosonde-speeds.toml', 12],
] as const) {
  void test(`the pitch of ${name} is that of its blades`, () => {
    const { scenario, airframe } = example(name);
    const flight = engine.start(scenario, airframe);
    const layout = poseLayout([...engine.fields, ...engine.telemetryFields]);
    const shape = engine.airframeShape(scenario, airframe);
    const [carriers, mix] = [carriersOf(shape), new Mix(RATE)];
    flight.step(1000 * fromS);
    const speeds: number[] = [];
    const sound = Float64Array.from({ length: LENGTH + RATE / 5 }, (_, index) => {
      if (index % ((TICKS * RATE) / 1000) === 0) {
        flight.step(TICKS);
        const pose = readPose(Float64Array.of(...flight.state(), ...flight.telemetry()), layout);
        const [north, east, down] = pose.position;
        // An ear that flies along hears no Doppler shift.
        const air = { ...pose.air, velocityMS: [0, 0, 0] } as const;
        const ear = [north - 2, east, down - 1] as const;
        mix.toward(momentOf(carriers, gainFor(shape), { pose: { ...pose, air }, ear, rate: 1 }));
        speeds.push(pose.rotors[0]?.speedRadS ?? Number.NaN);
      }
      return mix.next();
    });
    flight.dispose();
    const spectrum = spectrumOf(sound.subarray(sound.length - LENGTH), RATE);
    const [blades, speed] = [
      carriers[0]?.blades ?? 0,
      speeds.reduce((sum, own) => sum + own, 0) / speeds.length,
    ];
    const first = (blades * speed) / (2 * Math.PI);
    for (const tone of [1, 2, 3]) {
      const { hz } = strongest(spectrum, tone * first - 0.4 * first, tone * first + 0.4 * first);
      // All rotors of a hover turn almost as fast as each other, and none quite steadily.
      assert.ok(Math.abs(hz / (tone * first) - 1) < 0.01, `${String(tone)}: ${String(hz)} Hz`);
    }
    assert.ok(Math.max(...sound.map(Math.abs)) < 0.9, 'too loud');
    assert.ok(Math.max(...sound.map(Math.abs)) > 0.05, 'too soft');
    assert.ok(POLE_PAIRS > blades);
  });
}
