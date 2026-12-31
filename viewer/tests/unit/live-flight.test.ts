/** Pausing, stepping, turning back and taking over, with a flight that only takes notes (#40). */
import assert from 'node:assert/strict';
import { test } from 'node:test';

import type { PilotCommand } from '../../src/engine.ts';
import type { Loads } from '../../src/loading/loads.ts';
import { LiveFlight } from '../../src/physics/live-flight.ts';
import type { Steered } from '../../src/physics/live-flight.ts';
import type { EndedMessage, StateMessage } from '../../src/physics/messages.ts';

const LENGTH = 100;

function command(roll: number): PilotCommand {
  return { mode: 'angle', roll, pitch: 0, yaw: 0, throttle: 0 };
}

/** A flight of `LENGTH` ticks whose fingerprint is what it was told and when. */
function notebook(): Steered {
  const notes: string[] = [];
  let tick = 0;
  return {
    step: (ticks): number => {
      assert.ok(ticks >= 0, 'time does not run backward');
      const flown = Math.min(ticks, LENGTH - tick);
      tick += flown;
      return flown;
    },
    command: (given): void => {
      const said = given.mode === 'autopilot' ? given.motors.join('/') : String(given.roll);
      notes.push(`${String(tick)}:${said}`);
    },
    state: (): Float64Array => Float64Array.of(tick / 1000),
    telemetry: (): Float64Array => Float64Array.of(-tick),
    loading: (): Loads => ({ rotors: [], wing: { widthM: tick, strips: [] } }),
    finished: () => tick === LENGTH,
    stateHash: () => [...notes, `end ${String(tick)}`].join(' '),
    runLog: () => `log of ${notes.join(' ')}`,
    touchdownSpeed: () => undefined,
    dispose: (): void => undefined,
  };
}

/** A flight and what it says. The clock stands at `clock.now`. */
class Bench {
  now = 1000;
  readonly said: (StateMessage | EndedMessage)[] = [];
  readonly live = new LiveFlight({
    start: notebook,
    nowMs: (): number => this.now,
    send: (message): void => {
      this.said.push(message);
    },
  });

  /** Lets the clock run for `ms`, with an update every 8 ms. */
  wait(ms: number): void {
    for (let passed = 0; passed < ms; passed += 8) {
      this.now += 8;
      this.live.update();
    }
  }

  /** The last state that was sent. */
  get last(): StateMessage {
    const found = this.said.findLast((message) => message.kind === 'state');
    assert.ok(found !== undefined);
    return found;
  }

  get tick(): number {
    return -(this.last.rows.at(-1) ?? Number.NaN);
  }

  /** The ends that were reported. */
  get ends(): readonly EndedMessage[] {
    return this.said.filter((message) => message.kind === 'ended');
  }
}

/** What the pilot of these tests does: rolls at ticks 16 and 40, and ends the flight at 64. */
function piloted(): Bench {
  const bench = new Bench();
  bench.live.resume();
  bench.wait(16);
  bench.live.command(command(1));
  bench.wait(24);
  bench.live.command(command(2));
  bench.wait(24);
  bench.live.end();
  return bench;
}

const FLOWN = '16:1 40:2 end 64';

void test('a flight stands still until it is told to go on, and ends once', () => {
  const bench = new Bench();
  bench.wait(80);
  assert.deepEqual(bench.said, []);
  bench.live.resume();
  assert.equal(bench.tick, 0);
  assert.equal(bench.last.clock.speed, 1);
  bench.wait(40);
  assert.equal(bench.tick, 40);
  assert.equal(bench.last.clock.speed, 1);
  bench.live.pause();
  assert.deepEqual(bench.last.clock, { atMs: bench.now, flightMs: 40, speed: 0 });
  bench.wait(80);
  assert.equal(bench.tick, 40);
  bench.live.resume();
  bench.wait(800);
  assert.equal(bench.tick, LENGTH);
  assert.equal(bench.last.clock.speed, 0);
  assert.deepEqual(bench.ends, [{ kind: 'ended', fingerprint: 'end 100' }]);
  bench.live.resume();
  bench.live.command(command(9));
  bench.live.end();
  bench.wait(80);
  assert.equal(bench.ends.length, 1);
});

void test('every eighth tick is sent, whatever the speed, and the last', () => {
  const bench = new Bench();
  bench.live.setSpeed(4);
  bench.live.resume();
  bench.wait(8);
  assert.deepEqual([...bench.last.rows], [0.008, -8, 0.016, -16, 0.024, -24, 0.032, -32]);
  bench.live.setSpeed(0.25);
  bench.wait(16);
  assert.equal(bench.tick, 36);
  bench.live.step(7);
  assert.deepEqual([...bench.last.rows], [0.04, -40, 0.043, -43]);
  assert.equal(bench.last.clock.speed, 0);
  bench.live.step(1000);
  assert.equal(bench.tick, LENGTH);
  assert.equal(bench.ends.length, 1);
});

void test('a step of nothing still says where the flight is', () => {
  const bench = new Bench();
  bench.live.step(0);
  assert.equal(bench.said.length, 1);
  assert.equal(bench.tick, 0);
});

void test('a mission goes on from where it was turned back to, past what was flown', () => {
  const bench = new Bench();
  bench.live.step(50);
  bench.live.seek(20);
  assert.equal(bench.tick, 20);
  assert.equal(bench.last.flownMs, 50);
  bench.live.seek(80);
  assert.equal(bench.tick, 50, 'not beyond what was flown');
  bench.live.seek(-5);
  assert.equal(bench.tick, 0);
  bench.live.step(LENGTH);
  bench.live.seek(30);
  bench.live.step(LENGTH);
  assert.deepEqual(
    bench.ends.map(({ fingerprint }) => fingerprint),
    ['end 100', 'end 100'],
  );
});

void test('a piloted flight flown again gets the same commands at the same ticks', () => {
  const bench = piloted();
  assert.deepEqual(bench.ends, [
    {
      kind: 'ended',
      fingerprint: FLOWN,
      piloted: { log: 'log of 16:1 40:2', touchdownMS: undefined },
    },
  ]);
  for (const [tick, size] of [
    [0, 64],
    [15, 1],
    [16, 5],
    [17, 8],
    [40, 3],
    [63, 1],
  ] as const) {
    bench.live.seek(tick);
    const before = bench.ends.length;
    for (let steps = 0; steps < 64 && bench.ends.length === before; steps += 1) {
      bench.live.step(size);
    }
    assert.deepEqual(bench.ends.at(-1), { kind: 'ended', fingerprint: FLOWN }, String(tick));
  }
  bench.live.seek(64);
  assert.deepEqual(bench.ends.at(-1), { kind: 'ended', fingerprint: FLOWN }, 'its end is an end');
});

void test('taking over after turning back drops what came later', () => {
  const bench = piloted();
  bench.live.seek(24);
  assert.equal(bench.last.flownMs, 64);
  bench.live.command(command(3));
  bench.live.resume();
  bench.wait(8);
  assert.equal(bench.last.flownMs, 32);
  bench.wait(8);
  bench.live.end();
  const end = bench.ends.at(-1);
  assert.equal(end?.fingerprint, '16:1 24:3 end 40');
  assert.equal(end.piloted?.log, 'log of 16:1 24:3');
});

void test('a pilot who turns back finds the flight still where it had got to, and no further', () => {
  const bench = new Bench();
  bench.live.command(command(1));
  bench.live.resume();
  bench.wait(40);
  bench.live.seek(8);
  bench.live.resume();
  bench.wait(80);
  assert.equal(bench.tick, 40);
  assert.equal(bench.last.clock.speed, 0);
  assert.equal(bench.ends.length, 0);
  bench.live.command(command(2));
  bench.live.resume();
  bench.wait(80);
  assert.equal(bench.ends.at(-1)?.fingerprint, '0:1 40:2 end 100');
});

void test('a pause that comes after the end leaves the end as it is', () => {
  const bench = new Bench();
  bench.live.resume();
  bench.wait(800);
  assert.equal(bench.said.at(-1)?.kind, 'ended');
  bench.live.pause();
  assert.equal(bench.said.at(-1)?.kind, 'ended');
});

void test('loads come with each state while they are wanted, and at once where the flight stands', () => {
  const bench = new Bench();
  bench.live.step(4);
  assert.ok(!('loads' in bench.last));
  const before = bench.said.length;
  bench.live.sendLoads(true);
  assert.equal(bench.said.length, before + 1);
  bench.live.step(3);
  const [first, second] = bench.said
    .slice(before)
    .map((message) => (message.kind === 'state' ? message.loads : undefined));
  assert.deepEqual(first, { timeMs: 4, loads: { rotors: [], wing: { widthM: 4, strips: [] } } });
  assert.equal(second?.timeMs, 7);
  bench.live.sendLoads(false);
  bench.live.step(1);
  assert.ok(!('loads' in bench.last));
});

/** What a saved flight says when it is opened. */
function opened(fingerprint: string): { live: LiveFlight; said: (StateMessage | EndedMessage)[] } {
  const said: (StateMessage | EndedMessage)[] = [];
  const commands = [
    { tick: 20, command: command(0.5) },
    { tick: 40, command: command(-0.5) },
  ];
  const live = new LiveFlight({
    start: notebook,
    nowMs: (): number => 0,
    send: (message): void => {
      said.push(message);
    },
    recorded: { commands, ticks: 60, fingerprint },
  });
  return { live, said };
}

void test('a saved flight can be looked at from its start to its end at once, and then flies', () => {
  const { live, said } = opened('20:0.5 40:-0.5 end 60');
  const [first] = said;
  assert.ok(first?.kind === 'state');
  assert.deepEqual([first.flownMs, first.clock.flightMs, first.clock.speed], [60, 0, 0]);
  assert.deepEqual(Array.from(first.rows.slice(-2)), [0.06, -60]);
  assert.equal(said.length, 1);
  live.seek(30);
  live.step(1000);
  const ended = said.at(-1);
  assert.deepEqual(ended, { kind: 'ended', fingerprint: '20:0.5 40:-0.5 end 60' });
});

void test('a pilot can take over a saved flight, and one that ends otherwise is refused', () => {
  const { live, said } = opened('20:0.5 40:-0.5 end 60');
  live.seek(30);
  live.command(command(1));
  live.step(1000);
  const ended = said.at(-1);
  assert.ok(ended?.kind === 'ended');
  assert.equal(ended.fingerprint, '20:0.5 30:1 end 100');
  assert.equal(ended.piloted?.log, 'log of 20:0.5 30:1');
  assert.throws(() => opened('20:0.5 end 60'), /did not end as its log says/);
});
