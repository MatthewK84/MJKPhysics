/**
 * What to draw now: the flight one worker update ago, between the two latest states.
 *
 * The delay is one update, so that the moment to draw normally has a state on each side. If the
 * worker is late, the vehicle waits at the latest state; it is never drawn where it has not been.
 */
import { poseAt } from './interpolate.ts';
import type { Pose } from './interpolate.ts';
import { UPDATE_MS } from './physics/pacer.ts';

/** The two latest poses of a flight, and when it started. */
export class Playback {
  #previous: Pose | undefined;
  #latest: Pose | undefined;
  #startedMs = 0;

  /** Takes the pose of a new state, from a flight that started at `startedMs`. */
  receive(pose: Pose, startedMs: number): void {
    this.#previous = this.#latest ?? pose;
    this.#latest = pose;
    this.#startedMs = startedMs;
  }

  /** The pose to draw at `nowMs`, on the clock of `startedMs`; none before the first state. */
  at(nowMs: number): Pose | undefined {
    if (this.#previous === undefined || this.#latest === undefined) {
      return undefined;
    }
    const timeS = (nowMs - this.#startedMs - UPDATE_MS) / 1000;
    return poseAt(this.#previous, this.#latest, timeS);
  }
}
