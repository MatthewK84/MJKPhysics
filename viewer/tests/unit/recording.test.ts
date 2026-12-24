/** Keeping a pilot's commands, and finding those that are due (#39, #40). */
import assert from 'node:assert/strict';
import { test } from 'node:test';

import type { PilotCommand } from '../../src/engine.ts';
import { Recorder } from '../../src/physics/recording.ts';

function command(roll: number): PilotCommand {
  return { mode: 'angle', roll, pitch: 0, yaw: 0, throttle: 0 };
}

/** A recorder with a command at each of `ticks`, whose roll is the tick. */
function recorded(ticks: readonly number[]): Recorder {
  const recorder = new Recorder();
  for (const tick of ticks) {
    recorder.record(tick, command(tick));
  }
  return recorder;
}

/** The ticks of the commands from `from` to `to`. */
function ticksOf(recorder: Recorder, from: number, to: number): readonly number[] {
  return recorder.between(from, to).map(({ tick }) => tick);
}

void test('of several commands at one tick, the last is kept', () => {
  const recorder = new Recorder();
  assert.equal(recorder.empty, true);
  recorder.record(0, command(1));
  recorder.record(0, command(2));
  recorder.record(5, command(3));
  assert.equal(recorder.empty, false);
  assert.deepEqual(recorder.between(0, 6), [
    { tick: 0, command: command(2) },
    { tick: 5, command: command(3) },
  ]);
});

void test('commands are found from their first tick up to but not at the last', () => {
  const ticks = [0, 1, 7, 8, 30, 31];
  const recorder = recorded(ticks);
  for (let from = 0; from <= 33; from += 1) {
    for (let to = from; to <= 33; to += 1) {
      const wanted = ticks.filter((tick) => tick >= from && tick < to);
      assert.deepEqual(ticksOf(recorder, from, to), wanted, `${String(from)} to ${String(to)}`);
    }
  }
});

void test('a command drops those that were given later', () => {
  const recorder = recorded([0, 10, 20, 30]);
  recorder.record(15, command(1));
  assert.deepEqual(ticksOf(recorder, 0, 100), [0, 10, 15]);
});
