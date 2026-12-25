/**
 * Every example scenario, flown natively and in WebAssembly and compared at every tick (#33).
 *
 * Needs both builds: `npm run build:wasm`, and `cargo build -p mjk-cli --release --locked`. Run
 * with `npm run test:engine`. A new file in `scenarios/` is covered as soon as it is there.
 */
import assert from 'node:assert/strict';
import { execFileSync } from 'node:child_process';
import { readFileSync, readdirSync } from 'node:fs';
import path from 'node:path';
import { test } from 'node:test';
import { fileURLToPath } from 'node:url';

import { loadEngine } from '../src/engine.ts';
import type { Engine, Flight } from '../src/engine.ts';
import { describeDifference, firstDifference } from './compare.ts';
import type { Trace } from './compare.ts';

const ROOT = fileURLToPath(new URL('../../', import.meta.url));
const SCENARIOS = path.join(ROOT, 'scenarios');
const names = readdirSync(SCENARIOS, { recursive: true, encoding: 'utf8' }).filter((name) =>
  name.endsWith('.toml'),
);
const engine: Engine = await loadEngine(
  readFileSync(path.join(ROOT, 'viewer/src/wasm/mjk_wasm_bg.wasm')),
);
/** The state's and the telemetry's fields. */
const FIELDS = [...engine.fields, ...engine.telemetryFields];
/** Entries in a row: the fingerprint and the fields. */
const WIDTH = FIELDS.length + 1;

/** The trace of the scenario file at `file`, flown by the command line. */
function flyNatively(file: string): Trace {
  const output = execFileSync(path.join(ROOT, 'target/release/mjk'), ['trace', file, '-'], {
    maxBuffer: 2 ** 30,
  });
  const start = output.byteOffset;
  return new BigUint64Array(output.buffer.slice(start, start + output.byteLength));
}

/** The 64 bits of each of `numbers`. */
function bitsOf(numbers: Float64Array): BigUint64Array {
  return new BigUint64Array(numbers.buffer, numbers.byteOffset, numbers.length);
}

/** Writes the fingerprint, state and telemetry of `flight` now as row `row` of `trace`. */
function writeRow(trace: Trace, row: number, flight: Flight): void {
  const start = row * WIDTH;
  trace.set([BigInt(`0x${flight.stateHash()}`)], start);
  trace.set(bitsOf(flight.state()), start + 1);
  trace.set(bitsOf(flight.telemetry()), start + 1 + engine.fields.length);
}

/** The trace of `flight` to its end, or of its first `most` rows if it is longer. */
function flyInWebAssembly(flight: Flight, most: number): Trace {
  const trace = new BigUint64Array(most * WIDTH);
  writeRow(trace, 0, flight);
  let rows = 1;
  while (rows < most && flight.step(1) === 1) {
    writeRow(trace, rows, flight);
    rows += 1;
  }
  return trace.subarray(0, rows * WIDTH);
}

void test('there are scenarios to fly', () => {
  assert.ok(names.length > 0);
});

for (const name of names) {
  void test(`${name} is the same flight natively and in WebAssembly, at every tick`, () => {
    const file = path.join(SCENARIOS, name);
    const scenario = readFileSync(file, 'utf8');
    const airframe = readFileSync(
      path.join(path.dirname(file), engine.airframeFile(scenario)),
      'utf8',
    );
    const native = flyNatively(file);
    const flight = engine.start(scenario, airframe);
    // Room for one row more than the native flight has, so a longer one shows.
    const browser = flyInWebAssembly(flight, native.length / WIDTH + 1);
    flight.dispose();
    const difference = firstDifference(native, browser, FIELDS);
    if (difference !== undefined) {
      assert.fail(`${name}: ${describeDifference(difference)}`);
    }
  });
}
