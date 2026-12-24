/**
 * A flight flown by hand in WebAssembly, recorded, and flown again by `mjk replay` (#39).
 *
 * Needs both builds: `npm run build:wasm`, and `cargo build -p mjk-cli --release --locked`. Run
 * with `npm run test:engine`.
 */
import assert from 'node:assert/strict';
import { spawnSync } from 'node:child_process';
import { readFileSync } from 'node:fs';
import path from 'node:path';
import { test } from 'node:test';
import { fileURLToPath } from 'node:url';

import { EngineError, loadEngine } from '../src/engine.ts';
import type { Engine, Flight, PilotCommand, PilotMode } from '../src/engine.ts';

const ROOT = fileURLToPath(new URL('../../', import.meta.url));
const SCENARIOS = path.join(ROOT, 'scenarios');
const engine: Engine = await loadEngine(
  readFileSync(path.join(ROOT, 'viewer/src/wasm/mjk_wasm_bg.wasm')),
);
const MODES: readonly PilotMode[] = ['position', 'altitude', 'angle', 'acro'];

function start(name: string): Flight {
  const scenario = readFileSync(path.join(SCENARIOS, name), 'utf8');
  const airframe = readFileSync(path.join(SCENARIOS, engine.airframeFile(scenario)), 'utf8');
  return engine.start(scenario, airframe);
}

/** Sticks that never stand still, `index` steps in, 250 steps in each mode. */
function sticks(index: number): PilotCommand {
  const phase = index * 0.0137;
  return {
    mode: MODES[Math.floor(index / 250) % MODES.length] ?? 'position',
    roll: 0.6 * Math.sin(phase),
    pitch: 0.6 * Math.cos(1.7 * phase),
    yaw: 0.4 * Math.sin(0.6 * phase),
    throttle: 0.3 * Math.sin(0.9 * phase),
  };
}

/** What `mjk replay` prints for `log`, and its exit code. */
function replay(log: string): { readonly code: number | null; readonly report: string } {
  const result = spawnSync(path.join(ROOT, 'target/release/mjk'), ['replay', '-'], {
    input: log,
    encoding: 'utf8',
  });
  return { code: result.status, report: result.stdout + result.stderr };
}

for (const name of ['hover.toml', 'crazyflie-hover.toml', 'x500-hover.toml']) {
  void test(`${name} flown by hand replays natively to the same fingerprint`, () => {
    const flight = start(name);
    flight.step(6000);
    for (let index = 0; index < 1000 && !flight.finished(); index += 1) {
      flight.command(sticks(index));
      flight.step(8);
    }
    const log = flight.runLog();
    const hash = flight.stateHash();
    flight.dispose();
    assert.ok(log.includes(`"final_hash":"${hash}"`));
    const { code, report } = replay(log);
    assert.equal(code, 0, report);
    const changed = replay(log.replace('"position":{"roll":0.0', '"position":{"roll":0.001'));
    assert.equal(changed.code, 1, changed.report);
  });
}

void test('a command the engine refuses is an EngineError, and the flight goes on', () => {
  const flight = start('hover.toml');
  assert.throws(
    () => {
      flight.command({ mode: 'angle', roll: 2, pitch: 0, yaw: 0, throttle: 0 });
    },
    (error: unknown) => error instanceof EngineError && error.kind === 'ConfigError',
  );
  assert.equal(flight.step(100), 100);
  assert.equal(flight.touchdownSpeed(), undefined);
  flight.dispose();
});

void test('a piloted flight ends where it comes down, and says how fast', () => {
  const flight = start('hover.toml');
  flight.step(8000);
  flight.command({ mode: 'angle', roll: 0, pitch: 0, yaw: 0, throttle: -1 });
  flight.step(20_000);
  assert.equal(flight.finished(), true);
  assert.ok((flight.touchdownSpeed() ?? 0) > 8);
  assert.equal(replay(flight.runLog()).code, 0);
  flight.dispose();
});
