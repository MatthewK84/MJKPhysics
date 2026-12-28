/**
 * What to draw now: the flight one worker update ago, between two rows of its history.
 *
 * The delay is one update, so that the moment to draw normally has a row on each side. If the worker
 * is late, the vehicle waits at the latest row; it is never drawn where it has not been.
 */
import type { Loads } from './loading/loads.ts';
import { poseAt, poseLayout, readPose } from './interpolate.ts';
import type { Pose, PoseLayout } from './interpolate.ts';
import type { ReadyMessage, StateMessage, TimedLoads } from './physics/messages.ts';
import { UPDATE_MS } from './physics/pacer.ts';
import type { FlightClock } from './physics/pacer.ts';
import { History } from './time/history.ts';

/** So many moments' loads are kept: what is shown lags what is flown by one update. */
const LOADS_KEPT = 16;
/** Loads farther than this from the moment shown say nothing about it, in milliseconds of flight. */
const LOADS_NEAR_MS = 100;

/** In slow motion a row can be late by the tick that it waited for. */
function delayMs(speed: number): number {
  return UPDATE_MS * speed + (speed < 1 ? 1 : 0);
}

export class Playback {
  readonly history: History;
  readonly lengthMs: number;
  readonly #layout: PoseLayout;
  #clock: FlightClock = { atMs: 0, flightMs: 0, speed: 0 };
  #latestMs = 0;
  #flownMs = 0;
  /** The moment to show while the user looks for one. */
  #soughtMs: number | undefined;
  #loads: readonly TimedLoads[] = [];
  #heard = 0;

  constructor({ fields, lengthMs }: Pick<ReadyMessage, 'fields' | 'lengthMs'>) {
    this.#layout = poseLayout(fields);
    this.lengthMs = lengthMs;
    this.history = new History(lengthMs, fields.length, this.#layout.time);
  }

  /** How much of the flight there is to go back and forth in, in milliseconds. */
  get flownMs(): number {
    return this.#flownMs;
  }

  /** How fast the flight goes: 1 is as fast as the clock, and 0 stands. */
  get speed(): number {
    return this.#clock.speed;
  }

  /** How often loads have come. */
  get loadsHeard(): number {
    return this.#heard;
  }

  /** True while the flight's time goes on. */
  get running(): boolean {
    return this.#clock.speed > 0;
  }

  /** Takes what the worker has flown. */
  receive({ rows, clock, flownMs, loads }: Omit<StateMessage, 'kind'>): void {
    if (flownMs < this.#flownMs) {
      this.history.cut(flownMs);
      this.#loads = this.#loads.filter(({ timeMs }) => timeMs <= flownMs);
    }
    if (loads !== undefined) {
      this.#loads = [...this.#loads, loads].slice(-LOADS_KEPT);
      this.#heard += 1;
    }
    this.history.add(rows);
    const time = rows[rows.length - this.history.width + this.#layout.time] ?? 0;
    this.#latestMs = Math.round(time * 1000);
    this.#clock = clock;
    this.#flownMs = flownMs;
    if (clock.speed === 0 && clock.flightMs === this.#soughtMs) {
      this.#soughtMs = undefined;
    }
  }

  /** Shows the flight at `timeMs`, or the nearest that was flown, until the worker is there. */
  seek(timeMs: number): number {
    this.#soughtMs = Math.min(Math.max(Math.round(timeMs), 0), this.#flownMs);
    return this.#soughtMs;
  }

  /** The time in the flight to show at `nowMs`, in milliseconds. */
  timeAt(nowMs: number): number {
    const { atMs, flightMs, speed } = this.#clock;
    const running = flightMs + (nowMs - atMs) * speed - delayMs(speed);
    const time = speed === 0 ? flightMs : running;
    return this.#soughtMs ?? Math.min(Math.max(time, 0), this.#latestMs);
  }

  /** What the rotors and the wing carry about `timeMs`, if the worker was asked for it then. */
  loadsAt(timeMs: number): Loads | undefined {
    let nearest: TimedLoads | undefined;
    let apart = LOADS_NEAR_MS;
    for (const loads of this.#loads) {
      const own = Math.abs(loads.timeMs - timeMs);
      if (own <= apart) {
        nearest = loads;
        apart = own;
      }
    }
    return nearest?.loads;
  }

  /** The pose at `timeMs`; none before the first row. */
  poseAt(timeMs: number): Pose | undefined {
    const [before, after] = [this.history.before(timeMs), this.history.after(timeMs)];
    if (before === undefined) {
      return undefined;
    }
    const from = readPose(before, this.#layout);
    return after === undefined ? from : poseAt(from, readPose(after, this.#layout), timeMs / 1000);
  }
}
