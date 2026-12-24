/**
 * The engine's own flights with their time paused, slowed and turned back (#40): the end must be the
 * one of a flight that was left alone.
 *
 * Needs `npm run build:wasm`. Run with `npm run test:engine`.
 */
import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import { test } from 'node:test';
import { fileURLToPath } from 'node:url';

import { loadEngine } from '../src/engine.ts';
import type { Engine, Flight, PilotCommand } from '../src/engine.ts';
import { LiveFlight } from '../src/physics/live-flight.ts';
import type { EndedMessage, StateMessage } from '../src/physics/messages.ts';

function read(relative: string): string {
  return readFileSync(fileURLToPath(new URL(relative, import.meta.url)), 'utf8');
}

const engine: Engine = await loadEngine(
  readFileSync(fileURLToPath(new URL('../src/wasm/mjk_wasm_bg.wasm', import.meta.url))),
);
const scenario = read('../../scenarios/hover.toml');
const airframe = read('../../airframes/example-quadrotor.toml');
const LENGTH = 30_000;

function start(): Flight {
  return engine.start(scenario, airframe);
}

/** A live flight on a clock of its own, and the last things it said. */
class Bench {
  #now = 0;
  state: StateMessage | undefined;
  ended: EndedMessage | undefined;
  readonly live = new LiveFlight({
    start,
    nowMs: (): number => this.#now,
    send: (message): void => {
      if (message.kind === 'state') {
        this.state = message;
      } else {
        this.ended = message;
      }
    },
  });

  /** Runs for `ms` of the clock at `speed`. */
  run(speed: number, ms: number): void {
    this.live.setSpeed(speed);
    this.live.resume();
    for (let passed = 0; passed < ms; passed += 8) {
      this.#now += 8;
      this.live.update();
    }
    this.live.pause();
  }
}

function tilt(roll: number): PilotCommand {
  return { mode: 'angle', roll, pitch: 0, yaw: 0, throttle: 0 };
}

void test('a mission paused, stepped, slowed, sped up and turned back ends as it does alone', () => {
  const alone = start();
  alone.step(LENGTH);
  const bench = new Bench();
  bench.run(1, 1000);
  bench.live.step(1);
  bench.live.step(20);
  bench.run(0.1, 1000);
  bench.run(4, 2000);
  bench.live.seek(1234);
  bench.run(0.25, 400);
  bench.live.seek(5000);
  bench.live.seek(4999);
  bench.live.step(LENGTH);
  assert.equal(bench.ended?.fingerprint, alone.stateHash());
  assert.equal(bench.ended.piloted, undefined);
  alone.dispose();
});

void test('a piloted flight turned back and flown again ends as before', () => {
  const bench = new Bench();
  bench.run(1, 503);
  for (const roll of [0.3, -0.2, 0.1]) {
    bench.live.command(tilt(roll));
    bench.run(2, 200);
  }
  bench.live.end();
  const first = bench.ended;
  assert.ok(first?.piloted !== undefined);
  bench.live.seek(777);
  bench.run(0.5, 100);
  bench.live.seek(900);
  bench.live.step(LENGTH);
  assert.deepEqual(bench.ended, { kind: 'ended', fingerprint: first.fingerprint });
});

void test('taking over after turning back is taking over there the first time', () => {
  const bench = new Bench();
  bench.live.step(3000);
  bench.live.command(tilt(0.5));
  bench.live.step(100);
  bench.live.seek(900);
  bench.live.command(tilt(-0.4));
  bench.live.step(500);
  bench.live.end();
  const direct = start();
  direct.step(900);
  direct.command(tilt(-0.4));
  direct.step(500);
  assert.equal(bench.ended?.fingerprint, direct.stateHash());
  assert.equal(bench.ended.piloted?.log, direct.runLog());
  direct.dispose();
});
