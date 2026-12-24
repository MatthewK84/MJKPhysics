/** Keeping a pilot's commands and giving them again at the same ticks (#39). */
import assert from 'node:assert/strict';
import { test } from 'node:test';

import type { PilotCommand } from '../../src/engine.ts';
import { Recorder, Replayer } from '../../src/physics/recording.ts';
import type { Steered } from '../../src/physics/recording.ts';

function command(roll: number): PilotCommand {
  return { mode: 'angle', roll, pitch: 0, yaw: 0, throttle: 0 };
}

/** A flight that only writes down when it was given what. */
function notebook(): Steered & { readonly notes: string[]; readonly ticks: () => number } {
  const notes: string[] = [];
  let tick = 0;
  return {
    notes,
    ticks: () => tick,
    step: (ticks): number => {
      assert.ok(ticks >= 0, 'time does not run backward');
      tick += ticks;
      return ticks;
    },
    command: ({ roll }): void => {
      notes.push(`${String(tick)}: ${String(roll)}`);
    },
  };
}

void test('of several commands at one tick, the last is kept', () => {
  const recorder = new Recorder();
  assert.deepEqual(recorder.commands, []);
  recorder.record(0, command(1));
  recorder.record(0, command(2));
  recorder.record(5, command(3));
  assert.deepEqual(recorder.commands, [
    { tick: 0, command: command(2) },
    { tick: 5, command: command(3) },
  ]);
});

void test('every command is given at its own tick, whatever the size of the steps', () => {
  const commands = [0, 1, 7, 8, 30, 31].map((tick) => ({ tick, command: command(tick) }));
  const wanted = commands.map(({ tick }) => `${String(tick)}: ${String(tick)}`);
  for (const size of [1, 3, 8, 32, 100]) {
    const [flight, replayer] = [notebook(), new Replayer({ commands, ticks: 40 })];
    for (let steps = 0; steps < 40; steps += size) {
      assert.equal(replayer.finished, false);
      replayer.step(flight, size);
    }
    assert.deepEqual(flight.notes, wanted, `${String(size)} at a time`);
    assert.equal(flight.ticks(), 40, 'it ends where the recording does');
    assert.equal(replayer.finished, true);
  }
});
