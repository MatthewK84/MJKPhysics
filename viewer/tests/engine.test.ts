/**
 * The engine in WebAssembly, through the viewer's wrapper (#32).
 *
 * Needs both builds: `npm run build:wasm`, and `cargo build -p mjk-cli --release --locked` for the
 * native flight it is compared with. Run with `npm run test:engine`.
 */
import assert from 'node:assert/strict';
import { execFileSync } from 'node:child_process';
import { readFileSync } from 'node:fs';
import { test } from 'node:test';
import { fileURLToPath } from 'node:url';

import { EngineError, loadEngine } from '../src/engine.ts';
import type { Engine, Flight } from '../src/engine.ts';

/** The parts of a native run log this test reads. */
interface RunLog {
  readonly ticks: number;
  readonly final_hash: string;
  readonly checkpoints: readonly { readonly tick: number; readonly hash: string }[];
  readonly channels: readonly { readonly name: string; readonly values: readonly number[] }[];
}

const TICKS_PER_SAMPLE = 10;
const SQUARE = '../../scenarios/square.toml';

function pathOf(relative: string): string {
  return fileURLToPath(new URL(relative, import.meta.url));
}

function read(relative: string): string {
  return readFileSync(pathOf(relative), 'utf8');
}

const engine: Engine = await loadEngine(readFileSync(pathOf('../src/wasm/mjk_wasm_bg.wasm')));
const scenario = read(SQUARE);
const airframe = read('../../airframes/example-quadrotor.toml');

/** Flies the square with the command line and returns its log. */
function flyNatively(): RunLog {
  const output = execFileSync(
    pathOf('../../target/release/mjk'),
    ['run', pathOf(SQUARE), '--log', '-'],
    { encoding: 'utf8', maxBuffer: 2 ** 28, stdio: ['ignore', 'pipe', 'ignore'] },
  );
  return JSON.parse(output) as RunLog;
}

/** Steps `flight` by `ticks`, in the uneven steps of a 60 Hz display: 16 and 17 ticks. */
function advance(flight: Flight, ticks: number): void {
  let left = ticks;
  let size = 16;
  while (left > 0) {
    const flown = flight.step(Math.min(size, left));
    assert.ok(flown > 0, 'the flight ended early');
    left -= flown;
    size = size === 16 ? 17 : 16;
  }
}

void test('a flight matches the native one, fingerprint and state, every second to its end', () => {
  const native = flyNatively();
  const flight = engine.start(scenario, airframe);
  let tick = 0;
  for (const checkpoint of native.checkpoints) {
    advance(flight, checkpoint.tick - tick);
    tick = checkpoint.tick;
    assert.equal(flight.stateHash(), checkpoint.hash, `fingerprint at tick ${String(tick)}`);
    for (const { name, values } of native.channels) {
      const here = flight.state()[engine.fieldIndex(name)];
      assert.equal(here, values[tick / TICKS_PER_SAMPLE], `${name} at tick ${String(tick)}`);
    }
  }
  assert.equal(native.checkpoints.length, 61);
  assert.equal(tick, native.ticks);
  assert.equal(flight.stateHash(), native.final_hash);
  assert.equal(flight.finished(), true);
  assert.equal(flight.step(1), 0);
  flight.dispose();
});

void test('the state is read in place, and survives memory growing', () => {
  const flight = engine.start(scenario, airframe);
  const time = engine.fieldIndex('time');
  const before = flight.state();
  flight.step(250);
  assert.equal(flight.state(), before, 'no copy was made');
  assert.equal(before[time], 0.25);
  // Handing the engine 16 MB of text makes it ask for more memory, which ends every view.
  assert.throws(() => engine.airframeFile('#'.repeat(2 ** 24)), EngineError);
  assert.equal(before.length, 0, 'memory grew');
  assert.equal(flight.state().length, engine.fields.length);
  assert.equal(flight.state()[time], 0.25);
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
