/**
 * How many 1 ms steps of the flight are due, by the clock, at the speed that was asked for.
 *
 * Which steps are taken together never changes the flight, only when it is seen: the engine flies
 * the same ticks whatever this answers.
 */

/** Milliseconds between the worker's updates: 125 a second. */
export const UPDATE_MS = 8;

/** Ticks between two rows of what the worker sends: 125 a second of flight, at any speed. */
export const ROW_TICKS = 8;

/** The most steps in one update at normal speed, so a flight that is behind catches up over several. */
const MAX_STEPS = 32;

/** Milliseconds behind the clock at which the flight pauses instead of catching up. */
const MAX_BEHIND_MS = 250;

/** How the flight's time goes with the clock's: it was `flightMs` at `atMs`, and runs at `speed`. */
export interface FlightClock {
  readonly atMs: number;
  readonly flightMs: number;
  /** 1 is real time; 0 stands still. */
  readonly speed: number;
}

/** Keeps a flight to the clock. Times are in milliseconds, on any one clock. */
export class Pacer {
  #clock: FlightClock;
  #flown: number;

  /** Begins at `clock`, where the flight has flown a whole number of steps. */
  constructor(clock: FlightClock) {
    this.#clock = clock;
    this.#flown = clock.flightMs;
  }

  /** How the flight's time goes now. */
  get clock(): FlightClock {
    return this.#clock;
  }

  /**
   * The steps to take at `nowMs`. If the flight is too far behind, for example because the
   * computer slept, it stays where it is and the clock starts again from there.
   */
  due(nowMs: number): number {
    const { atMs, flightMs, speed } = this.#clock;
    const behind = Math.floor(flightMs + (nowMs - atMs) * speed) - this.#flown;
    if (behind > MAX_BEHIND_MS * speed) {
      this.#clock = { atMs: nowMs, flightMs: this.#flown, speed };
      return 0;
    }
    const steps = Math.min(Math.max(behind, 0), Math.ceil(MAX_STEPS * speed));
    this.#flown += steps;
    return steps;
  }
}
