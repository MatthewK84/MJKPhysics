/**
 * The physics engine, as the viewer uses it.
 *
 * Wraps the bindings that `npm run build:wasm` generates (`crates/mjk-wasm`). It adds three
 * things to them: engine errors with a kind the compiler knows, a check of the tick count before
 * JavaScript converts it, and a view of the state that survives WebAssembly memory growing.
 */
import { readDrawing } from './airframe/read-drawing.ts';
import type { AirframeShape } from './airframe/shape.ts';
import init, { Sim, airframe_drawing, airframe_file, snapshot_fields } from './wasm/mjk_wasm.js';
import type { InitInput } from './wasm/mjk_wasm.js';

/** What went wrong: a bad file, a state that is not finite, a solver, or the run itself. */
export type EngineErrorKind =
  'ConfigError' | 'NumericalError' | 'ConvergenceError' | 'SimulationError';

const KINDS: readonly EngineErrorKind[] = [
  'ConfigError',
  'NumericalError',
  'ConvergenceError',
  'SimulationError',
];

/**
 * How a pilot's sticks are read: as body rates, as tilt with the throttle as thrust, as tilt with
 * the throttle as climb rate, or as speed over the ground.
 */
export type PilotMode = 'acro' | 'angle' | 'altitude' | 'position';

/**
 * A pilot's sticks, each from −1 to 1: right, back and up are positive, and 0 is released. In acro
 * `roll`, `pitch` and `yaw` are body rates in rad/s instead.
 */
export interface PilotCommand {
  readonly mode: PilotMode;
  readonly roll: number;
  readonly pitch: number;
  readonly yaw: number;
  readonly throttle: number;
}

/** The most ticks one step takes: the largest unsigned 32-bit integer. */
const MAX_TICKS = 0xffffffff;

/** An error the engine reported, with its message. */
export class EngineError extends Error {
  readonly kind: EngineErrorKind;

  constructor(kind: EngineErrorKind, cause: Error) {
    super(cause.message, { cause });
    this.name = kind;
    this.kind = kind;
  }
}

/** The error to throw for `thrown`: an `EngineError` if the engine reported it. */
function converted(thrown: unknown): Error {
  if (!(thrown instanceof Error)) {
    return new Error(String(thrown));
  }
  const kind = KINDS.find((name) => name === thrown.name);
  return kind === undefined ? thrown : new EngineError(kind, thrown);
}

/** A scenario in flight. Call `dispose` when done with it, and nothing else after that. */
export class Flight {
  readonly #sim: Sim;
  readonly #memory: WebAssembly.Memory;
  readonly #fields: number;
  #view: Float64Array;

  constructor(sim: Sim, memory: WebAssembly.Memory, fields: number) {
    this.#sim = sim;
    this.#memory = memory;
    this.#fields = fields;
    this.#view = new Float64Array(memory.buffer, sim.snapshot_ptr(), fields);
  }

  /**
   * Advances by `ticks` milliseconds of flight, or by as many as are left, and returns how many
   * were flown.
   */
  step(ticks: number): number {
    if (!Number.isInteger(ticks) || ticks < 0 || ticks > MAX_TICKS) {
      throw new RangeError(`ticks must be a whole number from 0 to ${String(MAX_TICKS)}`);
    }
    try {
      return this.#sim.step(ticks);
    } catch (error) {
      throw converted(error);
    }
  }

  /**
   * The state now, read in place: the next step changes the numbers in it. Ask again after
   * anything else has used the engine, because a view ends when WebAssembly memory grows. Copy
   * it to keep a moment of the flight.
   */
  state(): Float64Array {
    if (this.#view.buffer !== this.#memory.buffer) {
      this.#view = new Float64Array(this.#memory.buffer, this.#sim.snapshot_ptr(), this.#fields);
    }
    return this.#view;
  }

  /**
   * Hands the vehicle to a pilot, whose sticks stay as `command` says until the next call. The
   * engine reads them every 20 ticks and records what it reads.
   */
  command(command: PilotCommand): void {
    const { mode, roll, pitch, yaw, throttle } = command;
    try {
      this.#sim.command(mode, roll, pitch, yaw, throttle);
    } catch (error) {
      throw converted(error);
    }
  }

  /** The flight so far as a run log, which `mjk replay` flies again and checks. */
  runLog(): string {
    try {
      return this.#sim.run_log();
    } catch (error) {
      throw converted(error);
    }
  }

  /** How fast a piloted flight was, in m/s, when it came down and so ended. */
  touchdownSpeed(): number | undefined {
    return this.#sim.touchdown_speed();
  }

  /** True at the scenario's end, or where a piloted flight came down. */
  finished(): boolean {
    return this.#sim.finished();
  }

  /** The fingerprint of the state now, as `mjk run` prints it. */
  stateHash(): string {
    return this.#sim.state_hash();
  }

  /** Frees the flight's memory. */
  dispose(): void {
    this.#sim.free();
  }
}

/** The loaded engine. */
export class Engine {
  readonly #memory: WebAssembly.Memory;

  /** The names of the state's fields, in order. */
  readonly fields: readonly string[];

  constructor(memory: WebAssembly.Memory, fields: readonly string[]) {
    this.#memory = memory;
    this.fields = fields;
  }

  /** The place in a flight's state of the field called `name`. */
  fieldIndex(name: string): number {
    const index = this.fields.indexOf(name);
    if (index < 0) {
      throw new RangeError(`the engine's state has no field called ${name}`);
    }
    return index;
  }

  /** The airframe file a scenario names, relative to the scenario's own file. */
  airframeFile(scenarioToml: string): string {
    try {
      return airframe_file(scenarioToml);
    } catch (error) {
      throw converted(error);
    }
  }

  /** The shape of the airframe a scenario names, from the text of both files. */
  airframeShape(scenarioToml: string, airframeToml: string): AirframeShape {
    try {
      return readDrawing(airframe_drawing(scenarioToml, airframeToml));
    } catch (error) {
      throw converted(error);
    }
  }

  /** Starts a scenario from the text of its file and of the airframe file it names. */
  start(scenarioToml: string, airframeToml: string): Flight {
    try {
      return new Flight(new Sim(scenarioToml, airframeToml), this.#memory, this.fields.length);
    } catch (error) {
      throw converted(error);
    }
  }
}

/** Loads the engine: from beside this module, or from `source`. */
export async function loadEngine(source?: InitInput): Promise<Engine> {
  const { memory } = await init(source === undefined ? undefined : { module_or_path: source });
  return new Engine(memory, snapshot_fields());
}
