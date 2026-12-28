/** Every example scenario over the ground that is drawn for it (#62). */
import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import path from 'node:path';
import { test } from 'node:test';

import { HILLS } from '../src/terrain/hills.ts';
import { Land, clearing } from '../src/terrain/land.ts';
import { EXAMPLES, ROOT, engine, example } from './examples.ts';

/** From one look at a flight to the next, in ticks. */
const OFTEN = 100;
/** Flights without `[ground]` start with the vehicle's center at a height of 0, and may dip as they start. */
const LOWEST_M = -0.001;

const hills = engine.landscape(readFileSync(path.join(ROOT, HILLS.file)), HILLS.startM);
const [NORTH, EAST, DOWN] = ['north', 'east', 'down'].map((name) => engine.fieldIndex(name));

for (const name of EXAMPLES) {
  void test(`${name} flies above the ground that is drawn`, () => {
    const { scenario, airframe, terrain } = example(name);
    const { rise, terrain: uneven } = engine.scenery(scenario, airframe, terrain);
    const land = uneven === undefined ? clearing(rise, hills) : new Land(uneven);
    const flight = engine.start(scenario, airframe, undefined, terrain);
    let lowestM = Infinity;
    do {
      const [north, east, down] = [NORTH, EAST, DOWN].map((field) => flight.state()[field ?? -1]);
      const groundM = land.heightM(north ?? NaN, east ?? NaN);
      lowestM = Math.min(lowestM, -(down ?? NaN) - groundM);
    } while (flight.step(OFTEN) > 0);
    flight.dispose();
    assert.ok(lowestM > LOWEST_M, `${String(lowestM)} m`);
  });
}

void test('what lands on a hillside stands on the hillside that is drawn', () => {
  const { scenario, airframe, terrain } = example('x500-hillside.toml');
  const { terrain: uneven } = engine.scenery(scenario, airframe, terrain);
  assert.ok(uneven !== undefined);
  const flight = engine.start(scenario, airframe, undefined, terrain);
  while (flight.step(1000) > 0);
  const [north, east, down] = [NORTH, EAST, DOWN].map((field) => flight.state()[field ?? -1]);
  flight.dispose();
  // Its reference point stands 0.231 m above level ground (`x500-landing.toml`), and this slopes by 10°.
  const heightM = -(down ?? NaN) - new Land(uneven).heightM(north ?? NaN, east ?? NaN);
  assert.ok(heightM > 0.2 && heightM < 0.26, String(heightM));
});
