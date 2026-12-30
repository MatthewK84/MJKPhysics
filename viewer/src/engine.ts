/**
 * The physics engine, as the viewer uses it.
 *
 * Wraps the bindings that `npm run build:wasm` generates (`crates/mjk-wasm`). It adds three
 * things to them: engine errors with a kind the compiler knows, a check of the tick count before
 * JavaScript converts it, and a view of the state that survives WebAssembly memory growing.
 */
import { readDrawing } from './airframe/read-drawing.ts';
import type { AirframeShape } from './airframe/shape.ts';
import { loadingLength, readLoads, readShape } from './loading/loads.ts';
import type { Loads, LoadingShape } from './loading/loads.ts';
import { readLandscape, readScenery } from './scenery/read-scenery.ts';
import type { SceneryShape } from './scenery/shape.ts';
import type { Landscape } from './terrain/land.ts';
import init, {
  Sim,
  airframe_drawing,
  airframe_file,
  airframe_name,
  landscape,
  loading_shape,
  scenery,
  snapshot_fields,
  telemetry_fields,
  terrain_file,
} from './wasm/mjk_wasm.js';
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

/** What an autopilot outside the engine had the aircraft do, as a run log keeps it (#74). */
export interface AutopilotOutputs {
  readonly mode: 'autopilot';
  /** The command to the ESC of each rotor, from 0 to 1. */
  readonly motors: readonly number[];
  /** Where each control surface goes, from −1 to 1; an aircraft without any has none. */
  readonly surfaces: readonly number[];
}

/** What a flight can be given. */
export type FlightInput = PilotCommand | AutopilotOutputs;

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

/** How many numbers there are in a flight's state and in its telemetry. */
interface RowSizes {
  readonly state: number;
  readonly telemetry: number;
  readonly loading: LoadingShape;
}

/** A scenario in flight. Call `dispose` when done with it, and nothing else after that. */
export class Flight {
  readonly #sim: Sim;
  readonly #memory: WebAssembly.Memory;
  readonly #sizes: RowSizes;
  #state: Float64Array;
  #telemetry: Float64Array;

  constructor(sim: Sim, memory: WebAssembly.Memory, sizes: RowSizes) {
    this.#sim = sim;
    this.#memory = memory;
    this.#sizes = sizes;
    this.#state = new Float64Array(memory.buffer, sim.snapshot_ptr(), sizes.state);
    this.#telemetry = new Float64Array(memory.buffer, sim.telemetry_ptr(), sizes.telemetry);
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
    const { buffer } = this.#memory;
    if (this.#state.buffer !== buffer) {
      this.#state = new Float64Array(buffer, this.#sim.snapshot_ptr(), this.#sizes.state);
    }
    return this.#state;
  }

  /**
   * What the instruments show now, read in place like the state. NaN stands for what this flight does
   * not have, such as an attitude asked for in acro.
   */
  telemetry(): Float64Array {
    const { buffer } = this.#memory;
    if (this.#telemetry.buffer !== buffer) {
      const { telemetry } = this.#sizes;
      this.#telemetry = new Float64Array(buffer, this.#sim.telemetry_ptr(), telemetry);
    }
    return this.#telemetry;
  }

  /**
   * Where the rotors and the main wing carry their thrust and lift now. The engine takes its models
   * once more for this, so ask only when it is shown.
   */
  loading(): Loads {
    const { loading } = this.#sizes;
    const start = this.#sim.loading();
    return readLoads(new Float64Array(this.#memory.buffer, start, loadingLength(loading)), loading);
  }

  /** The seed it flies with. */
  seed(): bigint {
    return this.#sim.seed();
  }

  /** The milliseconds from the scenario's start to its end. */
  length(): number {
    return this.#sim.length();
  }

  /**
   * Hands the vehicle to a pilot, whose sticks stay as `command` says until the next call. The
   * engine reads them every 20 ticks and records what it reads. An autopilot's outputs, which only a
   * recorded flight has, act at once and until the next.
   */
  command(command: FlightInput): void {
    try {
      if (command.mode === 'autopilot') {
        this.#sim.drive(Float64Array.from(command.motors), Float64Array.from(command.surfaces));
        return;
      }
      const { mode, roll, pitch, yaw, throttle } = command;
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

  /** The names of the telemetry's fields, in order. */
  readonly telemetryFields: readonly string[];

  /** How many rings, sectors and strips a flight's loading has. */
  readonly loadingShape: LoadingShape;

  constructor(
    memory: WebAssembly.Memory,
    fields: readonly string[],
    telemetryFields: readonly string[],
    loadingShape: LoadingShape,
  ) {
    this.#memory = memory;
    this.fields = fields;
    this.telemetryFields = telemetryFields;
    this.loadingShape = loadingShape;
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

  /** The terrain file a scenario names, relative to the scenario's own file, if it names one. */
  terrainFile(scenarioToml: string): string | undefined {
    return terrain_file(scenarioToml);
  }

  /** What the aircraft in an airframe file is called. */
  airframeName(airframeToml: string): string {
    try {
      return airframe_name(airframeToml);
    } catch (error) {
      throw converted(error);
    }
  }

  /** The shape of the airframe a scenario names, from the files. */
  airframeShape(scenarioToml: string, airframeToml: string, terrain?: Uint8Array): AirframeShape {
    try {
      return readDrawing(airframe_drawing(scenarioToml, airframeToml, terrain));
    } catch (error) {
      throw converted(error);
    }
  }

  /** The ground in a terrain file, with the start at a place north and east of its southwest corner. */
  landscape(terrain: Uint8Array, [north, east]: readonly [number, number]): Landscape {
    try {
      return readLandscape(landscape(terrain, north, east));
    } catch (error) {
      throw converted(error);
    }
  }

  /** What is around the flight, from the files. */
  scenery(scenarioToml: string, airframeToml: string, terrain?: Uint8Array): SceneryShape {
    try {
      return readScenery(scenery(scenarioToml, airframeToml, terrain));
    } catch (error) {
      throw converted(error);
    }
  }

  /**
   * Starts a scenario from the text of its file and of the airframe file it names, with `seed` in
   * place of its own if given, over the ground in `terrain`, the terrain file it names, if any.
   * `designToml` is the airframe its controllers were designed for, if they do not know what they fly.
   */
  start(
    scenarioToml: string,
    airframeToml: string,
    seed?: bigint,
    terrain?: Uint8Array,
    designToml?: string,
  ): Flight {
    try {
      const sizes = {
        state: this.fields.length,
        telemetry: this.telemetryFields.length,
        loading: this.loadingShape,
      };
      const sim = new Sim(scenarioToml, airframeToml, seed, terrain, designToml);
      return new Flight(sim, this.#memory, sizes);
    } catch (error) {
      throw converted(error);
    }
  }
}

/** Loads the engine: from beside this module, or from `source`. */
export async function loadEngine(source?: InitInput): Promise<Engine> {
  const { memory } = await init(source === undefined ? undefined : { module_or_path: source });
  return new Engine(memory, snapshot_fields(), telemetry_fields(), readShape(loading_shape()));
}
