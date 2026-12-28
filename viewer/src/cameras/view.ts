/** What a camera sees of a flight, and what it needs to know to see it (#38). */
import { Matrix4, Quaternion, Vector3 } from 'three/webgpu';

import type { GroundHeight } from '../terrain/land.ts';

/** Where a camera is, how it is turned, and how much it sees. On the screen's axes. */
export interface View {
  readonly position: Vector3;
  /** From the camera's axes, which look toward -Z with +Y up. */
  readonly attitude: Quaternion;
  /** The angle from the bottom of the picture to the top, in degrees. */
  readonly fovDeg: number;
  /** How much the lens bends straight lines: 0 is an ordinary lens, 1 a fisheye. */
  readonly bend: number;
}

/** What the cameras look at. */
export interface Subject {
  /** The vehicle's center of mass. */
  readonly place: Vector3;
  /** The flight's time, in seconds. */
  readonly timeS: number;
  readonly attitude: Quaternion;
  /** The distance across the vehicle, by which cameras keep theirs. */
  readonly spanM: number;
  /** Where a camera is mounted, from the center of mass, on the vehicle's own axes. */
  readonly mount: Vector3;
  /** How high the ground is around it. */
  readonly groundM: GroundHeight;
}

/** What a person does to the camera during one picture. */
export interface Steering {
  /** Rightward and downward, in radians. */
  readonly drag: readonly [right: number, down: number];
  /** How many times farther away to go, as a natural logarithm. */
  readonly zoom: number;
  /** Toward the picture's right, upward, and into the picture: each from -1 to 1. */
  readonly move: readonly [right: number, up: number, ahead: number];
}

export const NO_STEERING: Steering = { drag: [0, 0], zoom: 0, move: [0, 0, 0] };

/** One picture, as the cameras get to know it. */
export interface Moment {
  readonly subject: Subject;
  readonly steering: Steering;
  /** Since the picture before. */
  readonly dtS: number;
  /** The picture's width over its height. */
  readonly aspect: number;
}

/** A way of looking at a flight, with a memory of kind `State`. */
export interface CameraKind<State> {
  /** Starts at rest, where the camera would be if the subject had always been there. */
  readonly start: (subject: Subject) => State;
  /** Starts from a view that is on the screen, for a camera that has no place of its own. */
  readonly startFrom?: (view: View) => State;
  readonly step: (state: State, moment: Moment) => State;
  readonly view: (state: State, subject: Subject, aspect: number) => View;
}

const UP = new Vector3(0, 1, 0);

/** The attitude of a level camera at `from` that has `target` in the middle of its picture. */
export function lookingAt(from: Vector3, target: Vector3): Quaternion {
  return new Quaternion().setFromRotationMatrix(new Matrix4().lookAt(from, target, UP));
}

/** The lowest a camera goes, in meters above the ground. */
const LOWEST_M = 0.05;

/** `position`, or just above the ground if it is lower. */
export function aboveGround(position: Vector3, groundM: GroundHeight): Vector3 {
  const lowest = groundM(-position.z, position.x) + LOWEST_M;
  return new Vector3(position.x, Math.max(position.y, lowest), position.z);
}

/** An ordinary lens that sees 45 degrees from bottom to top. */
export const USUAL_LENS = { fovDeg: 45, bend: 0 } as const;
