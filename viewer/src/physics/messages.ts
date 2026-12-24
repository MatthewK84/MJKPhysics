/** What the page and the physics worker say to each other. */
import type { AirframeShape } from '../airframe/shape.ts';
import type { PilotCommand } from '../engine.ts';
import type { Recording } from './recording.ts';

/** From the page: fly the scenario called `scenario`. Sent once to each worker. */
export interface FlyMessage {
  readonly kind: 'fly';
  readonly scenario: string;
  /** Fly to this many seconds at once, show that moment and stop. If absent, fly to the end. */
  readonly pauseAtS?: number;
  /** Fly this piloted flight again. */
  readonly replay?: Recording;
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

/** From the page. */
export type PageMessage = FlyMessage | CommandMessage | EndMessage;

/** The flight is about to start: the names of the state's numbers, in order, and what flies. */
export interface ReadyMessage {
  readonly kind: 'ready';
  readonly fields: readonly string[];
  readonly airframe: AirframeShape;
}

/** The state after an update. The worker gives its buffer away, so nothing is copied twice. */
export interface StateMessage {
  readonly kind: 'state';
  readonly state: Float64Array<ArrayBuffer>;
  /** When flight time 0 was, in milliseconds since 1970: the page's clock counts from the same. */
  readonly startedMs: number;
}

/** The flight stands still at the moment asked for. */
export interface PausedMessage {
  readonly kind: 'paused';
}

/** What is left of a flight that a pilot flew. */
export interface PilotedFlight {
  readonly recording: Recording;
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
  /** Absent if nobody took over. */
  readonly piloted?: PilotedFlight;
}

/** The flight could not start or go on. */
export interface FailedMessage {
  readonly kind: 'failed';
  readonly reason: string;
}

/** From the worker. */
export type WorkerMessage =
  ReadyMessage | StateMessage | PausedMessage | EndedMessage | FailedMessage;
