/** A pilot's commands with the ticks they were given at, to fly the same flight again. */
import type { Flight, PilotCommand } from '../engine.ts';

export interface TimedCommand {
  readonly tick: number;
  readonly command: PilotCommand;
}

/** A piloted flight. */
export interface Recording {
  readonly commands: readonly TimedCommand[];
  /** The flight's length: a pilot may end it before the scenario does. */
  readonly ticks: number;
}

/** Keeps a pilot's commands. Of several at one tick, the last counts, as it does in the engine. */
export class Recorder {
  readonly #commands: TimedCommand[] = [];

  record(tick: number, command: PilotCommand): void {
    if (this.#commands.at(-1)?.tick === tick) {
      this.#commands.pop();
    }
    this.#commands.push({ tick, command });
  }

  /** The commands so far; none if nobody took over. */
  get commands(): readonly TimedCommand[] {
    return this.#commands;
  }
}

/** What flying a recording needs of a flight. */
export type Steered = Pick<Flight, 'step' | 'command'>;

/** Gives a flight the commands of a recording, which has at most one at each tick. */
export class Replayer {
  readonly #recording: Recording;
  #tick = 0;
  #next = 0;

  constructor(recording: Recording) {
    this.#recording = recording;
  }

  /** True at the recording's end. */
  get finished(): boolean {
    return this.#tick >= this.#recording.ticks;
  }

  /** Advances `flight` by `steps` ticks, or to the recording's end if that comes first. */
  step(flight: Steered, steps: number): void {
    const { commands, ticks } = this.#recording;
    const end = Math.min(this.#tick + steps, ticks);
    for (const { tick, command } of commands.slice(this.#next, this.#next + steps)) {
      if (tick >= end) {
        break;
      }
      this.#flyTo(flight, tick);
      flight.command(command);
      this.#next += 1;
    }
    this.#flyTo(flight, end);
  }

  #flyTo(flight: Steered, tick: number): void {
    flight.step(tick - this.#tick);
    this.#tick = tick;
  }
}
