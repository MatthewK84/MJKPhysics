/**
 * Where a flight's rotors and wing carry their load (#68): what a front end is given in WebAssembly is
 * what `mjk run --loading` logs natively, to the bit, at every row of the log.
 *
 * Needs `npm run build:wasm` and the command line in `target/release`.
 */
import assert from 'node:assert/strict';
import { execFileSync } from 'node:child_process';
import path from 'node:path';
import { test } from 'node:test';

import type { Flight } from '../src/engine.ts';
import { sectorAreas } from '../src/loading/loads.ts';
import type { DiskLoads, Loads } from '../src/loading/loads.ts';
import { ROOT, engine, example } from './examples.ts';

const { loadingShape: shape } = engine;

/** The log of a flight's loading, as columns by their name. */
function logged(file: string): ReadonlyMap<string, readonly number[]> {
  const mjk = path.join(ROOT, 'target/release/mjk');
  const text = execFileSync(mjk, ['run', file, '--loading', '-'], {
    encoding: 'utf8',
    maxBuffer: 2 ** 28,
  });
  const [head = '', ...lines] = text.trimEnd().split('\n');
  const rows = lines.map((line) => line.split(',').map(Number));
  return new Map(
    head.split(',').map((name, column) => [name, rows.map((row) => row[column] ?? Number.NaN)]),
  );
}

/** The mean over each ring of `values`, added up in the engine's order. */
function ringMeans(values: Float64Array): readonly number[] {
  return Array.from({ length: shape.rings }, (_, ring) => {
    const sectors = values.subarray(ring * shape.sectors, (ring + 1) * shape.sectors);
    return sectors.reduce((sum, value) => sum + value, 0) / shape.sectors;
  });
}

/** The columns of the log that `loads` gives, but for the time. */
function columnsOf(loads: Loads): ReadonlyMap<string, number> {
  const columns = new Map<string, number>();
  loads.rotors.forEach((disk, rotor) => {
    if (disk === undefined) {
      return;
    }
    ringMeans(disk.pressurePa).forEach((value, ring) => {
      columns.set(`rotor_pressure_${String(rotor)}_${String(ring)} (Pa)`, value);
    });
    ringMeans(disk.inducedMS).forEach((value, ring) => {
      columns.set(`rotor_induced_${String(rotor)}_${String(ring)} (m/s)`, value);
    });
  });
  loads.wing?.strips.forEach((strip, index) => {
    columns.set(`wing_lift_${String(index)} (N/m)`, strip.liftNM);
    columns.set(`wing_alpha_${String(index)} (rad)`, strip.alphaRad);
  });
  return columns;
}

function thrustOf(disk: DiskLoads): number {
  const areas = sectorAreas(disk, shape);
  return disk.pressurePa.reduce(
    (sum, pressure, index) => sum + pressure * (areas[Math.floor(index / shape.sectors)] ?? 0),
    0,
  );
}

function telemetry(flight: Flight, name: string): number {
  return flight.telemetry()[engine.telemetryFields.indexOf(name)] ?? Number.NaN;
}

for (const [name, rows, columns] of [
  ['crazyflie-hover.toml', 40, 64],
  ['fixed-wing/aerosonde-speeds.toml', 200, 64],
] as const) {
  void test(`the loading of ${name} is what the command line logs`, () => {
    const { file, scenario, airframe } = example(name);
    const log = logged(file);
    const flight = engine.start(scenario, airframe);
    for (let row = 0; row < rows; row += 1) {
      const shown = columnsOf(flight.loading());
      assert.equal(shown.size, columns);
      for (const [column, value] of shown) {
        assert.equal(value, log.get(column)?.[row], `${column}, row ${String(row)}`);
      }
      flight.step(10);
    }
    flight.dispose();
  });
}

void test('the sectors add up to the thrust that the instruments show', () => {
  const { scenario, airframe } = example('x500-hover.toml');
  const flight = engine.start(scenario, airframe);
  flight.step(400);
  const { rotors, wing } = flight.loading();
  assert.equal(wing, undefined);
  assert.equal(rotors.length, 4);
  rotors.forEach((disk, index) => {
    assert.ok(disk !== undefined);
    const thrust = telemetry(flight, `rotor_thrust_${String(index)}`);
    assert.ok(Math.abs(thrustOf(disk) - thrust) < 1e-9 * thrust, `rotor ${String(index)}`);
  });
  flight.dispose();
});

void test('asking for the loading changes nothing about the flight', () => {
  const { scenario, airframe } = example('fixed-wing/aerosonde-speeds.toml');
  const [asked, left] = [engine.start(scenario, airframe), engine.start(scenario, airframe)];
  for (let count = 0; count < 50; count += 1) {
    assert.equal(asked.loading().wing?.strips.length, shape.strips);
    asked.step(20);
  }
  left.step(1000);
  assert.equal(asked.stateHash(), left.stateHash());
  asked.dispose();
  left.dispose();
});
