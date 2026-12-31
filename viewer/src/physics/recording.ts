/** A pilot's commands, or an autopilot's outputs, with the ticks they were given at, to fly the same flight again. */
import type { FlightInput } from '../engine.ts';

export interface TimedCommand {
  readonly tick: number;
  readonly command: FlightInput;
}

/** Keeps what a flight was given. Of several at one tick, the last counts, as it does in the engine. */
export class Recorder {
  readonly #commands: TimedCommand[];

  /** Begins with `commands`, in order: those of a flight that was saved. */
  constructor(commands: readonly TimedCommand[] = []) {
    this.#commands = [...commands];
  }

  /** True if there are none. */
  get empty(): boolean {
    return this.#commands.length === 0;
  }

  /** Adds a command, given at `tick`. Those that were given then or later are dropped. */
  record(tick: number, command: FlightInput): void {
    this.#commands.splice(this.#firstFrom(tick), Infinity, { tick, command });
  }

  /** The commands from tick `from` up to but not at tick `to`, in order. */
  between(from: number, to: number): readonly TimedCommand[] {
    return this.#commands.slice(this.#firstFrom(from), this.#firstFrom(to));
  }

  /** The place of the first command at `tick` or later, or the end: found by halving. */
  #firstFrom(tick: number): number {
    let [low, high] = [0, this.#commands.length];
    while (low < high) {
      const middle = Math.floor((low + high) / 2);
      if ((this.#commands[middle]?.tick ?? Infinity) < tick) {
        low = middle + 1;
      } else {
        high = middle;
      }
    }
    return low;
  }
}
