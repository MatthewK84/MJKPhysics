/** A flight's pose, read from the engine's state, and the pose between two of them. */
import type { NedQuaternion, NedVector } from './frames.ts';

/** How far a rotor has turned since the start, in its own direction, and how fast it turns. */
export interface RotorTurn {
  readonly angleRad: number;
  readonly speedRadS: number;
}

/** Where the vehicle is and how it is turned, in the engine's axes, at a time in the flight. */
export interface Pose {
  readonly timeS: number;
  readonly position: NedVector;
  readonly attitude: NedQuaternion;
  /** In the airframe file's order. */
  readonly rotors: readonly RotorTurn[];
  /** Each control surface's deflection in radians, in the airframe file's order. */
  readonly surfaces: readonly number[];
}

/** The places of a pose's numbers in the engine's state. */
export interface PoseLayout {
  readonly time: number;
  readonly position: readonly [number, number, number];
  readonly attitude: readonly [number, number, number, number];
  readonly rotors: readonly { readonly angle: number; readonly speed: number }[];
  readonly surfaces: readonly number[];
}

/** The place of the field called `name` among the engine's `fields`. */
function placeOf(fields: readonly string[], name: string): number {
  const place = fields.indexOf(name);
  if (place < 0) {
    throw new RangeError(`the engine's state has no field called ${name}`);
  }
  return place;
}

/** Finds a pose's numbers by the names of the engine's `fields`. */
export function poseLayout(fields: readonly string[]): PoseLayout {
  const place = (name: string): number => placeOf(fields, name);
  const rotors = fields.filter((name) => name.startsWith('rotor_angle_'));
  return {
    time: place('time'),
    position: [place('north'), place('east'), place('down')],
    attitude: [place('attitude_w'), place('attitude_x'), place('attitude_y'), place('attitude_z')],
    rotors: rotors.map((_, index) => ({
      angle: place(`rotor_angle_${String(index)}`),
      speed: place(`rotor_speed_${String(index)}`),
    })),
    surfaces: fields.filter((name) => name.startsWith('surface_angle_')).map(place),
  };
}

/** The number at `place` in `state`. */
function numberAt(state: Float64Array, place: number): number {
  const value = state[place];
  if (value === undefined) {
    throw new RangeError(`the state has no number at ${String(place)}`);
  }
  return value;
}

/** The pose in `state`. */
export function readPose(state: Float64Array, layout: PoseLayout): Pose {
  const [north, east, down] = layout.position;
  const [w, x, y, z] = layout.attitude;
  return {
    timeS: numberAt(state, layout.time),
    position: [numberAt(state, north), numberAt(state, east), numberAt(state, down)],
    attitude: [numberAt(state, w), numberAt(state, x), numberAt(state, y), numberAt(state, z)],
    rotors: layout.rotors.map(({ angle, speed }) => ({
      angleRad: numberAt(state, angle),
      speedRadS: numberAt(state, speed),
    })),
    surfaces: layout.surfaces.map((angle) => numberAt(state, angle)),
  };
}

/** The number a `share` of the way from `from` to `to`; exactly `to` at the end. */
function between(from: number, to: number, share: number): number {
  return from * (1 - share) + to * share;
}

/**
 * The attitude a `share` of the way from `a` to `b`, turning the short way around.
 *
 * `q` and `-q` are the same attitude, so `b` changes sign when it is on the far side of `a`. The
 * blend is linear, then scaled back to length 1. Between two states 8 ms apart that is within
 * 0.001 degrees of turning at a steady rate, even at 1000 degrees a second.
 */
function blendAttitude(a: NedQuaternion, b: NedQuaternion, share: number): NedQuaternion {
  const dot = a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3];
  const sign = dot < 0 ? -1 : 1;
  const w = between(a[0], sign * b[0], share);
  const x = between(a[1], sign * b[1], share);
  const y = between(a[2], sign * b[2], share);
  const z = between(a[3], sign * b[3], share);
  const length = Math.hypot(w, x, y, z);
  return [w / length, x / length, y / length, z / length];
}

/**
 * The rotors a `share` of the way from `from` to `to`.
 *
 * The angles count whole turns, so a rotor that turns several times between two states still turns
 * all of them. In 8 ms a rotor's speed changes by 30 rad/s at most in the example flights, which puts
 * the angle off by less than 2 degrees.
 */
function blendRotors(
  from: readonly RotorTurn[],
  to: readonly RotorTurn[],
  share: number,
): readonly RotorTurn[] {
  return to.map((end, index) => {
    const start = from[index] ?? end;
    return {
      angleRad: between(start.angleRad, end.angleRad, share),
      speedRadS: between(start.speedRadS, end.speedRadS, share),
    };
  });
}

/** The pose at `timeS`, between `from` and `to`; the nearer of the two outside them. */
export function poseAt(from: Pose, to: Pose, timeS: number): Pose {
  if (timeS >= to.timeS || to.timeS <= from.timeS) {
    return to;
  }
  if (timeS <= from.timeS) {
    return from;
  }
  const share = (timeS - from.timeS) / (to.timeS - from.timeS);
  return {
    timeS,
    position: [
      between(from.position[0], to.position[0], share),
      between(from.position[1], to.position[1], share),
      between(from.position[2], to.position[2], share),
    ],
    attitude: blendAttitude(from.attitude, to.attitude, share),
    rotors: blendRotors(from.rotors, to.rotors, share),
    surfaces: to.surfaces.map((end, index) => between(from.surfaces[index] ?? end, end, share)),
  };
}
