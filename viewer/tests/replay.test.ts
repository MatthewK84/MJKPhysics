/**
 * Saved flights, flown again on the page (#70): one flown by hand here, and one that `mjk run` wrote.
 *
 * Needs both builds, as `pilot.test.ts`.
 */
import assert from 'node:assert/strict';
import { spawnSync } from 'node:child_process';
import { mkdtempSync, readFileSync, rmSync } from 'node:fs';
import { tmpdir } from 'node:os';
import path from 'node:path';
import { test } from 'node:test';

import type { Flight } from '../src/engine.ts';
import { LiveFlight } from '../src/physics/live-flight.ts';
import type { EndedMessage, StateMessage } from '../src/physics/messages.ts';
import { readRunLog, shortened } from '../src/replay/run-log.ts';
import type { RecordedFlight } from '../src/replay/run-log.ts';
import { ROOT, engine, example } from './examples.ts';

/** Opens the flight in `log`, flies it to its end, and returns what it said. */
function flown(
  log: RecordedFlight,
  terrain?: Uint8Array,
): readonly (StateMessage | EndedMessage)[] {
  const said: (StateMessage | EndedMessage)[] = [];
  const live = new LiveFlight({
    start: (): Flight =>
      engine.start(log.scenarioText, log.airframeText, log.seed, terrain, log.designText),
    nowMs: (): number => 0,
    send: (message): void => {
      said.push(message);
    },
    recorded: log,
  });
  live.step(log.ticks);
  return said;
}

void test('a flight flown by hand ends as it did, from the part of its log that the page keeps', () => {
  const { scenario, airframe } = example('x500-hover.toml');
  const flight = engine.start(scenario, airframe, 2n ** 64n - 3n);
  flight.step(6007);
  for (let index = 0; index < 700; index += 1) {
    const [roll, pitch] = [0.5 * Math.sin(index / 40), 0.4 * Math.cos(index / 55)];
    const mode = index < 350 ? 'position' : 'acro';
    flight.command({ mode, roll, pitch, yaw: 0.1, throttle: 0.2 });
    flight.step(7);
  }
  const [log, hash] = [flight.runLog(), flight.stateHash()];
  flight.dispose();
  const kept = shortened(log);
  assert.ok(kept.length < log.length / 4, `${String(kept.length)} of ${String(log.length)}`);
  const said = flown(readRunLog(kept));
  assert.deepEqual(said.at(-1), { kind: 'ended', fingerprint: hash });
  const [first] = said;
  assert.ok(first?.kind === 'state' && first.flownMs === 6007 + 4900);
});

void test('a flight that an autopilot flew ends as it did, and a pilot can take it over', () => {
  const { scenario, airframe } = example('x500-hover.toml');
  const flight = engine.start(scenario, airframe);
  for (let index = 0; index < 500; index += 1) {
    const lift = 0.55 + 0.02 * Math.sin(index / 9);
    flight.command({ mode: 'autopilot', motors: [lift, lift, lift + 0.001, lift], surfaces: [] });
    flight.step(2);
  }
  const [log, hash] = [readRunLog(flight.runLog()), flight.stateHash()];
  assert.equal(log.commands.length, 500);
  flight.command({ mode: 'position', roll: 0, pitch: 0, yaw: 0, throttle: 0 });
  assert.equal(flight.step(2000), 2000);
  assert.throws(() => {
    flight.command({ mode: 'autopilot', motors: [0.5, 0.5, 0.5, 0.5], surfaces: [] });
  }, /a pilot flies/);
  flight.dispose();
  assert.deepEqual(flown(log).at(-1), { kind: 'ended', fingerprint: hash });
});

void test('a route that an autopilot steered ends as it did', () => {
  const { scenario, airframe } = example('fixed-wing/x8-rectangle.toml');
  const flight = engine.start(scenario, airframe);
  for (let index = 0; index < 100; index += 1) {
    const surfaces = [0.1 * Math.sin(index / 9), -0.1];
    flight.command({ mode: 'autopilot', motors: [0.6, 0, 0, 0], surfaces });
    flight.step(5);
  }
  const [log, hash] = [readRunLog(flight.runLog()), flight.stateHash()];
  flight.dispose();
  assert.equal(log.commands.length, 100);
  assert.deepEqual(flown(log).at(-1), { kind: 'ended', fingerprint: hash });
});

/** The log that `mjk run` writes of the example `name` with `options`. */
function ran(name: string, options: readonly string[]): RecordedFlight {
  const folder = mkdtempSync(path.join(tmpdir(), 'mjk-replay-'));
  const file = path.join(folder, 'log.json');
  const { status, stderr } = spawnSync(
    path.join(ROOT, 'target/release/mjk'),
    ['run', path.join(ROOT, 'scenarios', name), '--log', file, ...options],
    { encoding: 'utf8' },
  );
  assert.equal(status, 0, stderr);
  const log = readRunLog(readFileSync(file, 'utf8'));
  rmSync(folder, { recursive: true });
  return log;
}

void test('a run of a batch ends as it did, under controllers that do not know its numbers', () => {
  const log = ran('x500-landing.toml', ['--sample', '3']);
  assert.ok(log.designText !== undefined && log.designText !== log.airframeText);
  assert.deepEqual(flown(log).at(-1), { kind: 'ended', fingerprint: log.fingerprint });
});

void test('a log that mjk run wrote over the foothills ends as it did there', () => {
  const name = 'fixed-wing/x8-foothills.toml';
  const log = ran(name, []);
  assert.ok(log.terrainFile !== undefined);
  assert.deepEqual(flown(log, example(name).terrain).at(-1), {
    kind: 'ended',
    fingerprint: log.fingerprint,
  });
});
