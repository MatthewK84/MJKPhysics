/** What the page and the physics worker say to each other. */
import type { AirframeShape } from '../airframe/shape.ts';
import type { PilotCommand } from '../engine.ts';
import type { Loads, LoadingShape } from '../loading/loads.ts';
import type { RecordedFlight } from '../replay/run-log.ts';
import type { SceneryShape } from '../scenery/shape.ts';
import type { Landscape } from '../terrain/land.ts';
import type { FlightClock } from './pacer.ts';
import type { AircraftScenarios } from './scenario-files.ts';

/** From the page: fly the scenario called `scenario`. Sent once to each worker. */
export interface FlyMessage {
  readonly kind: 'fly';
  readonly scenario: string;
  /** Fly with this seed, not the scenario's own. */
  readonly seed?: bigint;
  /** Fly to this many seconds at once, show that moment and stand still. If absent, fly on. */
  readonly pauseAtS?: number;
  /** Send the loads of the rotors and the wing too, from the start. */
  readonly loads?: boolean;
  /** Fly this again, and not the scenario among the page's files. */
  readonly recorded?: RecordedFlight;
}

/** From the page: stand still, or go on. */
export interface PauseMessage {
  readonly kind: 'pause' | 'resume';
}

/** From the page: fly this many ticks more at once, and stand still. */
export interface StepMessage {
  readonly kind: 'step';
  readonly ticks: number;
}

/** From the page: let the flight's time go this many times as fast as the clock. */
export interface SpeedMessage {
  readonly kind: 'speed';
  readonly speed: number;
}

/** From the page: go to this tick, which has been flown before, and stand still. */
export interface SeekMessage {
  readonly kind: 'seek';
  readonly tick: number;
}

/** From the page: the pilot's sticks have moved. The first one takes over from the mission. */
export interface CommandMessage {
  readonly kind: 'command';
  readonly command: PilotCommand;
}

/** From the page: the pilot has flown enough. */
export interface EndMessage {
  readonly kind: 'end';
}

/** From the page: send the loads of the rotors and the wing with each state from now on, or no more. */
export interface LoadsMessage {
  readonly kind: 'loads';
  readonly wanted: boolean;
}

/** From the page. */
export type PageMessage =
  | FlyMessage
  | PauseMessage
  | StepMessage
  | SpeedMessage
  | SeekMessage
  | CommandMessage
  | LoadsMessage
  | EndMessage;

/** Every scenario there is to choose from. It comes first, so that one that is not there can be replaced. */
export interface LibraryMessage {
  readonly kind: 'library';
  readonly library: readonly AircraftScenarios[];
}

/** The flight is about to start: the names of a row's numbers, in order, and what flies. */
export interface ReadyMessage {
  readonly kind: 'ready';
  readonly fields: readonly string[];
  /** The scenario's length, in milliseconds of flight. */
  readonly lengthMs: number;
  /** The seed it flies with. */
  readonly seed: bigint;
  readonly airframe: AirframeShape;
  readonly scenery: SceneryShape;
  /** How the loads are laid out. */
  readonly loading: LoadingShape;
}

/** The hills around a flight over even ground, or why there are none. They come some time after it starts. */
export interface HillsMessage {
  readonly kind: 'hills';
  readonly hills: Landscape | { readonly missing: string };
}

/** What the rotors and the wing carry at `timeMs` of the flight. */
export interface TimedLoads {
  readonly timeMs: number;
  readonly loads: Loads;
}

/** What was flown since the last one. The worker gives its buffer away, so nothing is copied twice. */
export interface StateMessage {
  readonly kind: 'state';
  /** At least one row, one after another: the state and then the telemetry, oldest first. */
  readonly rows: Float64Array<ArrayBuffer>;
  /** How the flight's time goes from here. The page's clock counts from 1970 too. */
  readonly clock: FlightClock;
  /** How much of the flight there is to go back and forth in. */
  readonly flownMs: number;
  /** At the last row, if the page wants them. */
  readonly loads?: TimedLoads;
}

/** What is left of a flight that a pilot flew. */
export interface PilotedFlight {
  /** The flight as a run log, which `mjk replay` flies again and checks. */
  readonly log: string;
  /** How fast it came down, in m/s, if it did. */
  readonly touchdownMS: number | undefined;
}

/**
 * The flight is over, with the fingerprint that `mjk run` prints for the scenario, or `mjk replay`
 * checks for a piloted flight.
 */
export interface EndedMessage {
  readonly kind: 'ended';
  readonly fingerprint: string;
  /** Absent if nobody took over, or if this flight was reported before and is flown again. */
  readonly piloted?: PilotedFlight;
}

/** The flight could not start or go on. */
export interface FailedMessage {
  readonly kind: 'failed';
  readonly reason: string;
}

/** From the worker. */
export type WorkerMessage =
  LibraryMessage | ReadyMessage | HillsMessage | StateMessage | EndedMessage | FailedMessage;
