/**
 * How many 1 ms steps of the flight are due, by the clock.
 *
 * Which steps are taken together never changes the flight, only when it is seen: the engine flies
 * the same ticks whatever this answers.
 */

/** Milliseconds between the worker's updates: 125 states a second. */
export const UPDATE_MS = 8;

/** The most steps in one update, so a flight that is behind catches up over several. */
const MAX_STEPS = 32;

/** Milliseconds behind the clock at which the flight pauses instead of catching up. */
const MAX_BEHIND_MS = 250;

/** Keeps a flight to the clock. Times are in milliseconds, on any one clock. */
export class Pacer {
  #startedMs: number;
  #flown = 0;

  constructor(nowMs: number) {
    this.#startedMs = nowMs;
  }

  /** When the flight would have started, had it never paused. */
  get startedMs(): number {
    return this.#startedMs;
  }

  /**
   * The steps to take at `nowMs`. If the flight is too far behind, for example because the
   * computer slept, it stays where it is and the clock starts again from there.
   */
  due(nowMs: number): number {
    const behind = Math.floor(nowMs - this.#startedMs) - this.#flown;
    if (behind > MAX_BEHIND_MS) {
      this.#startedMs = nowMs - this.#flown;
      return 0;
    }
    const steps = Math.min(Math.max(behind, 0), MAX_STEPS);
    this.#flown += steps;
    return steps;
  }
}
