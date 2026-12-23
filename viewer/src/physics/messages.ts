/** What the page and the physics worker say to each other. */
import type { AirframeShape } from '../airframe/shape.ts';

/** From the page: fly the scenario called `scenario`. Sent once to each worker. */
export interface FlyMessage {
  readonly kind: 'fly';
  readonly scenario: string;
  /** Fly to this many seconds at once, show that moment and stop. If absent, fly to the end. */
  readonly pauseAtS?: number;
}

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

/** The scenario is over, with the fingerprint `mjk run` prints for it. */
export interface EndedMessage {
  readonly kind: 'ended';
  readonly fingerprint: string;
}

/** The flight could not start or go on. */
export interface FailedMessage {
  readonly kind: 'failed';
  readonly reason: string;
}

/** From the worker. */
export type WorkerMessage =
  ReadyMessage | StateMessage | PausedMessage | EndedMessage | FailedMessage;
