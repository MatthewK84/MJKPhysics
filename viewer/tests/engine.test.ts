/**
 * The engine in WebAssembly, through the viewer's wrapper (#32).
 *
 * Needs `npm run build:wasm`. Run with `npm run test:engine`, which also compares every example
 * scenario with its native flight (`scenarios.test.ts`).
 */
import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import { test } from 'node:test';
import { fileURLToPath } from 'node:url';

import { EngineError, loadEngine } from '../src/engine.ts';
import type { Engine } from '../src/engine.ts';
import { rotorsOf } from '../src/airframe/shape.ts';
import { poseLayout, readPose } from '../src/interpolate.ts';
import { NO_WASH } from '../src/downwash/wash.ts';
import { airAt, flowOf } from '../src/plants/flow.ts';
import type { Pose } from '../src/interpolate.ts';

function pathOf(relative: string): string {
  return fileURLToPath(new URL(relative, import.meta.url));
}

function read(relative: string): string {
  return readFileSync(pathOf(relative), 'utf8');
}

const engine: Engine = await loadEngine(readFileSync(pathOf('../src/wasm/mjk_wasm_bg.wasm')));
const scenario = read('../../scenarios/square.toml');
const airframe = read('../../airframes/example-quadrotor.toml');

void test('the size of the steps does not change the flight, which stops at its end', () => {
  const [whole, uneven] = [engine.start(scenario, airframe), engine.start(scenario, airframe)];
  assert.equal(whole.step(60_001), 60_000);
  // The steps of a 60 Hz display.
  let size = 16;
  while (uneven.step(size) > 0) {
    size = size === 16 ? 17 : 16;
  }
  assert.equal(uneven.stateHash(), whole.stateHash());
  assert.equal(uneven.finished(), true);
  assert.equal(whole.step(1), 0);
  whole.dispose();
  uneven.dispose();
});

void test('the state is read in place, and survives memory growing', () => {
  const flight = engine.start(scenario, airframe);
  const time = engine.fieldIndex('time');
  const [before, instruments] = [flight.state(), flight.telemetry()];
  flight.step(250);
  assert.equal(flight.state(), before, 'no copy was made');
  assert.equal(flight.telemetry(), instruments);
  assert.equal(before[time], 0.25);
  // Handing the engine 16 MB of text makes it ask for more memory, which ends every view.
  assert.throws(() => engine.airframeFile('#'.repeat(2 ** 24)), EngineError);
  assert.equal(before.length, 0, 'memory grew');
  assert.equal(flight.state().length, engine.fields.length);
  assert.equal(flight.state()[time], 0.25);
  assert.equal(flight.telemetry().length, engine.telemetryFields.length);
  assert.ok((flight.telemetry()[engine.telemetryFields.indexOf('rotor_thrust_0')] ?? 0) > 1);
  assert.equal(flight.length(), 60_000);
  flight.step(250);
  assert.equal(flight.state()[time], 0.5);
  flight.dispose();
});

void test("a bad file is a ConfigError with the engine's message", () => {
  assert.throws(
    () => engine.start(scenario, 'schema_version = 1'),
    (error: unknown) =>
      error instanceof EngineError &&
      error.kind === 'ConfigError' &&
      error.name === 'ConfigError' &&
      error.message.includes('example-quadrotor.toml'),
  );
  assert.throws(
    () => engine.start('schema_version = "one"', airframe),
    (error: unknown) => error instanceof EngineError && error.message.includes('schema_version'),
  );
});

void test('a state that is not finite is a NumericalError, and the flight stays there', () => {
  const push = '\n[[events]]\npush = { time_s = 0.1, velocity_m_s = [1e300, 0.0, 0.0] }\n';
  const flight = engine.start(scenario + push, airframe);
  const numerical = (error: unknown): boolean =>
    error instanceof EngineError && error.kind === 'NumericalError';
  assert.throws(() => flight.step(1000), numerical);
  const stopped = flight.state()[engine.fieldIndex('time')];
  assert.throws(() => flight.step(1000), numerical);
  assert.equal(flight.state()[engine.fieldIndex('time')], stopped);
  flight.dispose();
});

void test('a seed takes the place of the own one of the scenario', () => {
  const windy = read('../../scenarios/windy-hover.toml');
  const seeds = [undefined, 14n, 2n ** 64n - 1n];
  const flights = seeds.map((seed) => engine.start(windy, airframe, seed));
  assert.deepEqual(
    flights.map((flight) => flight.seed()),
    [14n, 14n, 2n ** 64n - 1n],
  );
  const [own, same, other] = flights.map((flight) => {
    flight.step(1000);
    const hash = flight.stateHash();
    flight.dispose();
    return hash;
  });
  assert.equal(own, same);
  assert.notEqual(own, other);
});

void test('an airframe file says what the aircraft is called', () => {
  assert.equal(engine.airframeName(airframe), 'Example quadrotor');
  assert.throws(() => engine.airframeName('kind = 3'), EngineError);
});

void test('a tick count that is not a whole number in range is refused before the engine sees it', () => {
  const flight = engine.start(scenario, airframe);
  for (const ticks of [-1, 0.5, Number.NaN, Number.POSITIVE_INFINITY, 2 ** 32]) {
    assert.throws(() => flight.step(ticks), RangeError);
  }
  assert.equal(flight.state()[engine.fieldIndex('time')], 0);
  flight.dispose();
});

void test('a scenario names its airframe, and an unknown field is refused', () => {
  assert.equal(engine.airframeFile(scenario), '../airframes/example-quadrotor.toml');
  assert.throws(() => engine.fieldIndex('altitude'), RangeError);
});

void test('moving a rotor in the airframe file moves the drawn one by as much', () => {
  const moved = airframe.replace('[159.1, 159.1, -35]', '[179.1, 164.1, -45]');
  assert.notEqual(moved, airframe);
  const [before, after] = [airframe, moved].map((text) =>
    rotorsOf(engine.airframeShape(scenario, text)),
  );
  assert.ok(before !== undefined && after !== undefined);
  assert.equal(before.length, 4);
  const by = [0.02, 0.005, -0.01];
  before.forEach(({ index, hub }, place) => {
    hub.forEach((value, axis) => {
      const expected = value + (index === 0 ? (by[axis] ?? Number.NaN) : 0);
      assert.ok(Math.abs((after[place]?.hub[axis] ?? Number.NaN) - expected) < 1e-12);
    });
  });
});

void test('an airframe is drawn as its file says, and a bad file is a ConfigError', () => {
  const shape = engine.airframeShape(scenario, airframe);
  assert.equal(shape.frameMaterial, 'plastic');
  assert.equal(shape.color, '#2f6fde');
  assert.equal(shape.landingGear?.kind, 'skids');
  assert.ok(shape.massKg > 1 && shape.massKg < 2, String(shape.massKg));
  // The file puts the center of pressure 10 mm above the reference point.
  const [forward, right, down] = shape.reference;
  const pressure = shape.centerOfPressure ?? [];
  assert.deepEqual(pressure.slice(0, 2), [forward, right]);
  assert.ok(Math.abs((pressure[2] ?? Number.NaN) - (down - 0.01)) < 1e-12);
  const [propeller] = shape.propellers;
  assert.equal(propeller?.blades, 2);
  assert.equal(propeller.stations.length, 18);
  assert.equal(propeller.stations.at(-1)?.radiusRatio, 1);
  assert.deepEqual(propeller.section[0], [1, 0]);
  assert.deepEqual(
    propeller.rotors.map(({ spin }) => spin),
    ['ccw', 'ccw', 'cw', 'cw'],
  );
  assert.throws(
    () => engine.airframeShape(scenario, 'kind = 3'),
    (error: unknown) => error instanceof EngineError && error.kind === 'ConfigError',
  );
});

const route = read('../../scenarios/fixed-wing/x8-rectangle.toml');
const x8 = read('../../airframes/skywalker-x8.toml');

void test('an aircraft has wings cut into strips, with a flap where its elevon is', () => {
  const shape = engine.airframeShape(route, x8);
  assert.equal(shape.wings.length, 4);
  const [right] = shape.wings;
  assert.deepEqual(
    right?.strips.map(({ flap }) => flap?.surface),
    [undefined, undefined, 1, undefined],
  );
  assert.deepEqual(right.section[0]?.[0], 1);
  const root = right.strips[0]?.ends[0];
  assert.deepEqual(root?.leadingEdge, [0.36, 0, 0]);
  assert.ok(Math.abs(Math.hypot(...root.aft) - 0.62) < 1e-12);
});

void test('an aircraft has hinges and a body', () => {
  const shape = engine.airframeShape(route, x8);
  const [left, elevon] = shape.surfaces;
  assert.deepEqual([left?.name, elevon?.name, elevon?.index], ['left elevon', 'right elevon', 1]);
  assert.ok(elevon !== undefined && elevon.minRad < 0 && elevon.maxRad > 0);
  assert.ok(Math.abs(Math.hypot(...elevon.axis) - 1) < 1e-12);
  assert.equal(shape.fuselages[0]?.length, 8);
  assert.equal(shape.fuselages[0][0]?.widthM, 0.03);
});

void test("an aircraft's elevons move apart in a turn", () => {
  const flight = engine.start(route, x8);
  assert.equal(flight.length(), 240_000);
  flight.step(35_000);
  const [one, other] = [0, 1].map(
    (index) => flight.state()[engine.fieldIndex(`surface_angle_${String(index)}`)],
  );
  assert.ok(one !== undefined && other !== undefined && Math.abs(one - other) > 1e-4);
  flight.dispose();
});

const crash = read('../../scenarios/x500-crash.toml');
const x500 = read('../../airframes/holybro-x500-v2.toml');

void test('what is around a flight is as its file says', () => {
  const { solids, battery, rise, load, ropeM } = engine.scenery(crash, x500);
  assert.deepEqual(
    solids.map(({ kind }) => kind),
    ['pole', 'trunk', 'crown', 'building'],
  );
  assert.deepEqual(solids[0]?.center, [10, 0.25, -3]);
  assert.deepEqual(solids[3]?.size, [4, 6, 3]);
  assert.ok(Math.abs(solids[3].attitude[3] - Math.sin(Math.PI / 18)) < 1e-12);
  assert.equal(battery?.length, 3);
  assert.deepEqual([load, ropeM, rise], [undefined, undefined, { north: 0, east: 0 }]);
  const slung = engine.scenery(read('../../scenarios/x500-slung-load.toml'), x500);
  assert.deepEqual([slung.load, slung.ropeM], [[0.15, 0.15, 0.1], 1.5]);
  assert.throws(() => engine.scenery('kind = 3', x500), EngineError);
});

void test('the wind that moves the plants is the one that the vehicle flies in', () => {
  // Without the turbulence, and with the same wind at every height.
  const text = read('../../scenarios/windy-hover.toml');
  const even = text.replace(/^(profile|turbulence) = .*$/gmu, '');
  assert.notEqual(even, text);
  const quadrotor = read('../../airframes/example-quadrotor.toml');
  const { wind } = engine.scenery(even, quadrotor);
  assert.ok(wind !== undefined);
  const flight = engine.start(even, quadrotor);
  const layout = poseLayout([...engine.fields, ...engine.telemetryFields]);
  for (const ticks of [14_000, 2000, 500, 500, 1000, 1500, 5000]) {
    flight.step(ticks);
    const state = Float64Array.of(...flight.state(), ...flight.telemetry());
    const { timeS, position, air } = readPose(state, layout);
    const at = [position[0], position[1]] as const;
    const flow = flowOf(wind, { timeS, at, crossedM: air.crossedM }, NO_WASH);
    const [north, east] = airAt(flow, at);
    assert.ok(Math.abs(north - air.windMS[0]) < 0.01, String(timeS));
    assert.ok(Math.abs(east - air.windMS[1]) < 0.01, String(timeS));
    assert.equal(air.thrustsN.length, 4);
  }
  flight.dispose();
  // Near the ground the wind of the scenario is slower than the 8 m/s at 10 m.
  const low = engine.scenery(text, quadrotor).wind?.steadyMS[1] ?? 0;
  assert.ok(Math.abs(low - (8 * Math.log(2 / 0.03)) / Math.log(10 / 0.03)) < 1e-9);
  assert.equal(engine.scenery(crash, x500).wind, undefined);
});

void test('a propeller that breaks off is a thing of its own', () => {
  const flight = engine.start(crash, x500);
  const layout = poseLayout([...engine.fields, ...engine.telemetryFields]);
  const poseNow = (): Pose =>
    readPose(Float64Array.of(...flight.state(), ...flight.telemetry()), layout);
  flight.step(5000);
  assert.deepEqual(
    poseNow().loose.parts,
    Array.from({ length: 5 }, () => undefined),
  );
  flight.step(500);
  const { loose, rotors, position } = poseNow();
  assert.deepEqual(
    rotors.map(({ isBare }) => isBare),
    [true, false, false, false],
  );
  const [north = Number.NaN] = loose.parts[0]?.position ?? [];
  assert.ok(Math.abs(north - position[0]) < 2);
  flight.dispose();
});
