/**
 * A flight whose time can be paused, stepped, slowed, sped up and turned back (#40).
 *
 * The engine only flies forward. To go back, the flight is flown again from its start, with the
 * pilot's commands at the ticks they were given at, so it is the same flight to the bit. Nothing here
 * can change a flight except a pilot's command.
 */
import type { Flight, PilotCommand } from '../engine.ts';
import type { EndedMessage, StateMessage } from './messages.ts';
import { Pacer, ROW_TICKS } from './pacer.ts';
import type { FlightClock } from './pacer.ts';
import { Recorder } from './recording.ts';
import type { RecordedFlight } from '../replay/run-log.ts';

/** What is needed of the engine's flight. */
export type Steered = Pick<
  Flight,
  | 'step'
  | 'command'
  | 'state'
  | 'telemetry'
  | 'loading'
  | 'finished'
  | 'stateHash'
  | 'runLog'
  | 'touchdownSpeed'
  | 'dispose'
>;

/** A copy of a flight's state and telemetry at one tick. */
type Row = Float64Array<ArrayBuffer>;

/** What the flight needs of the worker. */
export interface FlightDeck {
  /** The flight at tick 0. */
  readonly start: () => Steered;
  /** Milliseconds on the clock that the page counts by too. */
  readonly nowMs: () => number;
  readonly send: (message: StateMessage | EndedMessage) => void;
  /** Send the loads from the start. */
  readonly loads?: boolean;
  /** A flight that was saved, to be flown again. */
  readonly recorded?: Pick<RecordedFlight, 'commands' | 'ticks' | 'fingerprint'> | undefined;
}

export class LiveFlight {
  readonly #deck: FlightDeck;
  readonly #commands: Recorder;
  #flight: Steered;
  #tick = 0;
  /** The flight has been given every command from before this tick. */
  #heard = 0;
  /** The last tick of what has been flown: turning back does not lower it, taking over does. */
  #flown = 0;
  /** The flight's end, once it is known. */
  #end: number | undefined;
  /** True while a pilot's flight is flown again, until the pilot takes over. */
  #again = false;
  #speed = 1;
  /** There is one while the flight runs. */
  #pacer: Pacer | undefined;
  #loads: boolean;

  constructor(deck: FlightDeck) {
    this.#deck = deck;
    this.#flight = deck.start();
    this.#loads = deck.loads === true;
    this.#commands = new Recorder(deck.recorded?.commands);
    if (deck.recorded !== undefined) {
      this.#foresee(deck.recorded);
    }
  }

  /**
   * Flies a saved flight to its end at once, so that all of it can be looked at, and goes back to its start.
   * Throws if it ends otherwise than it did.
   */
  #foresee({ ticks, fingerprint }: Pick<RecordedFlight, 'ticks' | 'fingerprint'>): void {
    this.#again = true;
    this.#flown = ticks;
    const rows = this.#rowsTo(ticks);
    if (this.#tick !== ticks || this.#flight.stateHash() !== fingerprint) {
      throw new Error(
        'This flight did not end as its log says: another version of the engine flew it, or over other terrain.',
      );
    }
    this.#end = ticks;
    this.#restart();
    this.#send(...rows);
  }

  /** Goes on from here. At the end there is nothing to go on to. */
  resume(): void {
    if (this.#pacer === undefined && this.#tick !== this.#end) {
      this.#run();
      this.#send(this.#row());
    }
  }

  /** Stands still. A flight that does so already, or has just ended, has nothing to add. */
  pause(): void {
    if (this.#pacer !== undefined) {
      this.#pacer = undefined;
      this.#send(this.#row());
    }
  }

  /** Flies `ticks` more at once, and stands still there. */
  step(ticks: number): void {
    this.#pacer = undefined;
    this.#advance(ticks);
  }

  /** Runs at `speed` from now on: 1 is real time. */
  setSpeed(speed: number): void {
    this.#speed = speed;
    if (this.#pacer !== undefined) {
      this.#run();
    }
  }

  /** Stands still at `tick`, or at the nearest that has been flown. */
  seek(tick: number): void {
    this.#pacer = undefined;
    const target = Math.min(Math.max(Math.round(tick), 0), this.#flown);
    if (target < this.#tick) {
      this.#restart();
    }
    this.#again = !this.#commands.empty;
    this.#flyTo(target);
    this.#send(this.#row());
    if (this.#tick === this.#end) {
      this.#finish();
    }
  }

  /**
   * Hands the vehicle to the pilot. What was flown after this tick, before the time was turned back,
   * is dropped. A command that comes after the end does nothing.
   */
  command(command: PilotCommand): void {
    if (this.#tick === this.#end) {
      return;
    }
    this.#flight.command(command);
    this.#commands.record(this.#tick, command);
    this.#heard = this.#tick + 1;
    this.#flown = this.#tick;
    this.#end = undefined;
    this.#again = false;
  }

  /** Sends the loads with each state from now on, or no more. */
  sendLoads(wanted: boolean): void {
    this.#loads = wanted;
    if (wanted && this.#pacer === undefined) {
      this.#send(this.#row());
    }
  }

  /** Ends the flight where it is, and reports it. */
  end(): void {
    if (this.#tick === this.#end) {
      return;
    }
    this.#pacer = undefined;
    this.#send(this.#row());
    this.#finish();
  }

  /** Flies the steps that are due by the clock. Called every few milliseconds. */
  update(): void {
    const steps = this.#pacer?.due(this.#deck.nowMs()) ?? 0;
    if (steps > 0) {
      this.#advance(steps);
    }
  }

  /** Back to the start. */
  #restart(): void {
    this.#flight.dispose();
    this.#flight = this.#deck.start();
    this.#tick = 0;
    this.#heard = 0;
  }

  #run(): void {
    const { nowMs } = this.#deck;
    this.#pacer = new Pacer({ atMs: nowMs(), flightMs: this.#tick, speed: this.#speed });
  }

  /** Where flying on stops of itself: a flight's end, or how far a pilot's got. */
  get #limit(): number {
    return this.#end ?? (this.#again ? this.#flown : Infinity);
  }

  /** Flies up to `ticks` more, sends every row on the way, and stops at the end. */
  #advance(ticks: number): void {
    const rows = this.#rowsTo(Math.min(this.#tick + ticks, this.#limit));
    const over = this.#flight.finished() || this.#tick === this.#end;
    if (over || this.#tick >= this.#limit) {
      this.#pacer = undefined;
    }
    this.#send(...(rows.length === 0 ? [this.#row()] : rows));
    if (over) {
      this.#finish();
    }
  }

  /** Flies to `target` or the flight's end, and returns every row on the way. */
  #rowsTo(target: number): readonly Row[] {
    const rows: Row[] = [];
    while (this.#tick < target && !this.#flight.finished()) {
      const row = (Math.floor(this.#tick / ROW_TICKS) + 1) * ROW_TICKS;
      this.#flyTo(Math.min(row, target));
      rows.push(this.#row());
    }
    return rows;
  }

  /** Flies to `tick` or the flight's end, with each command at the tick it was given at. */
  #flyTo(tick: number): void {
    for (const { tick: at, command } of this.#commands.between(this.#heard, tick)) {
      this.#tick += this.#flight.step(at - this.#tick);
      this.#flight.command(command);
      this.#heard = at + 1;
    }
    this.#tick += this.#flight.step(tick - this.#tick);
    this.#flown = Math.max(this.#flown, this.#tick);
  }

  #finish(): void {
    this.#end = this.#tick;
    const fingerprint = this.#flight.stateHash();
    const newlyPiloted = !this.#commands.empty && !this.#again;
    this.#deck.send({
      kind: 'ended',
      fingerprint,
      ...(newlyPiloted
        ? { piloted: { log: this.#flight.runLog(), touchdownMS: this.#flight.touchdownSpeed() } }
        : {}),
    });
  }

  /** A copy of the state and the telemetry now. */
  #row(): Row {
    const [state, telemetry] = [this.#flight.state(), this.#flight.telemetry()];
    const row = new Float64Array(state.length + telemetry.length);
    row.set(state);
    row.set(telemetry, state.length);
    return row;
  }

  #clock(): FlightClock {
    const still = { atMs: this.#deck.nowMs(), flightMs: this.#tick, speed: 0 };
    return this.#pacer?.clock ?? still;
  }

  #send(...rows: readonly Row[]): void {
    const width = rows[0]?.length ?? 0;
    const together = new Float64Array(rows.length * width);
    rows.forEach((row, index) => {
      together.set(row, index * width);
    });
    this.#deck.send({
      kind: 'state',
      rows: together,
      clock: this.#clock(),
      flownMs: this.#flown,
      ...(this.#loads ? { loads: { timeMs: this.#tick, loads: this.#flight.loading() } } : {}),
    });
  }
}
