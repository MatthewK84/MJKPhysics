/** A flight's pose, read from the engine's state, and the pose between two of them. */
import { moved, turned } from './airframe/vectors.ts';
import type { NedQuaternion, NedVector } from './frames.ts';

/** How far a rotor has turned since the start, in its own direction, and how fast it turns. */
export interface RotorTurn {
  readonly angleRad: number;
  readonly speedRadS: number;
  /** True once its propeller has come off. */
  readonly isBare?: boolean;
}

/** Where something is and how it is turned, in the engine's axes. */
export interface Placement {
  readonly position: NedVector;
  readonly attitude: NedQuaternion;
}

/** What moves on its own beside the vehicle. */
export interface Loose {
  /** The rope's ends, at the vehicle and at the load. */
  readonly rope?: readonly [top: NedVector, end: NedVector];
  readonly load?: Placement;
  /** Each rotor's propeller and then the battery: where it is, once it has come off. */
  readonly parts: readonly (Placement | undefined)[];
}

/** Where the vehicle is and how it is turned, in the engine's axes, at a time in the flight. */
export interface Pose {
  readonly timeS: number;
  /** The center of mass of the whole vehicle: also where it was once a part has come off. */
  readonly position: NedVector;
  readonly attitude: NedQuaternion;
  /** In the airframe file's order. */
  readonly rotors: readonly RotorTurn[];
  /** Each control surface's deflection in radians, in the airframe file's order. */
  readonly surfaces: readonly number[];
  readonly loose: Loose;
  readonly air: Air;
}

/** The air around the vehicle, and what its rotors do to it. */
export interface Air {
  /** The wind where the vehicle is, in m/s. */
  readonly windMS: NedVector;
  /** The vehicle's own velocity, in m/s. */
  readonly velocityMS: NedVector;
  /** How much of each gust it has crossed, in meters; NaN for gusts there are not. */
  readonly crossedM: readonly number[];
  /** Each rotor's thrust in newtons; NaN for rotors there are not. */
  readonly thrustsN: readonly number[];
}

/** Still air, and rotors at rest. */
export const NO_AIR: Air = {
  windMS: [0, 0, 0],
  velocityMS: [0, 0, 0],
  crossedM: [],
  thrustsN: [],
};

type Places3 = readonly [number, number, number];
type Places4 = readonly [number, number, number, number];

/** The places of a placement's numbers. */
interface PlacementLayout {
  readonly position: Places3;
  readonly attitude: Places4;
}

/** The places of a pose's numbers in the engine's state. */
export interface PoseLayout {
  readonly time: number;
  readonly vehicle: PlacementLayout;
  /** How far the center of mass has moved in the vehicle. */
  readonly shift: Places3;
  readonly rope: readonly [top: Places3, end: Places3];
  readonly load: PlacementLayout;
  readonly parts: readonly PlacementLayout[];
  readonly rotors: readonly { readonly angle: number; readonly speed: number }[];
  readonly surfaces: readonly number[];
  readonly wind: Places3;
  readonly velocity: Places3;
  readonly crossed: readonly number[];
  readonly thrusts: readonly number[];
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
  const three = (before: string, after = ''): Places3 => [
    place(`${before}north${after}`),
    place(`${before}east${after}`),
    place(`${before}down${after}`),
  ];
  const four = (before: string, after = ''): Places4 => [
    place(`${before}attitude_w${after}`),
    place(`${before}attitude_x${after}`),
    place(`${before}attitude_y${after}`),
    place(`${before}attitude_z${after}`),
  ];
  const parts = fields.filter((name) => name.startsWith('part_north_'));
  const rotors = fields.filter((name) => name.startsWith('rotor_angle_'));
  return {
    time: place('time'),
    vehicle: { position: three(''), attitude: four('') },
    shift: [place('mass_center_x'), place('mass_center_y'), place('mass_center_z')],
    rope: [three('rope_top_'), three('rope_end_')],
    load: { position: three('load_'), attitude: four('load_') },
    parts: parts.map((_, index) => ({
      position: three('part_', `_${String(index)}`),
      attitude: four('part_', `_${String(index)}`),
    })),
    rotors: rotors.map((_, index) => ({
      angle: place(`rotor_angle_${String(index)}`),
      speed: place(`rotor_speed_${String(index)}`),
    })),
    surfaces: fields.filter((name) => name.startsWith('surface_angle_')).map(place),
    wind: three('wind_'),
    velocity: three('velocity_'),
    crossed: fields.filter((name) => name.startsWith('gust_crossed_')).map(place),
    thrusts: fields.filter((name) => name.startsWith('rotor_thrust_')).map(place),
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

function vectorAt(state: Float64Array, [x, y, z]: Places3): NedVector {
  return [numberAt(state, x), numberAt(state, y), numberAt(state, z)];
}

function placementAt(state: Float64Array, { position, attitude }: PlacementLayout): Placement {
  const [w, x, y, z] = attitude;
  return {
    position: vectorAt(state, position),
    attitude: [numberAt(state, w), numberAt(state, x), numberAt(state, y), numberAt(state, z)],
  };
}

/** The placement in `state`; none if its numbers are NaN, which stands for what is not there. */
function presentAt(state: Float64Array, layout: PlacementLayout): Placement | undefined {
  const isAbsent = Number.isNaN(numberAt(state, layout.position[0]));
  return isAbsent ? undefined : placementAt(state, layout);
}

function readLoose(state: Float64Array, layout: PoseLayout): Loose {
  const load = presentAt(state, layout.load);
  const parts = layout.parts.map((part) => presentAt(state, part));
  if (load === undefined) {
    return { parts };
  }
  const [top, end] = layout.rope;
  return { rope: [vectorAt(state, top), vectorAt(state, end)], load, parts };
}

/** The pose in `state`. */
export function readPose(state: Float64Array, layout: PoseLayout): Pose {
  const { position, attitude } = placementAt(state, layout.vehicle);
  const shift = turned(attitude, vectorAt(state, layout.shift));
  const loose = readLoose(state, layout);
  return {
    timeS: numberAt(state, layout.time),
    position: moved(position, shift, -1),
    attitude,
    rotors: layout.rotors.map(({ angle, speed }, index) => ({
      angleRad: numberAt(state, angle),
      speedRadS: numberAt(state, speed),
      isBare: loose.parts[index] !== undefined,
    })),
    surfaces: layout.surfaces.map((angle) => numberAt(state, angle)),
    loose,
    air: {
      windMS: vectorAt(state, layout.wind),
      velocityMS: vectorAt(state, layout.velocity),
      crossedM: layout.crossed.map((at) => numberAt(state, at)),
      thrustsN: layout.thrusts.map((at) => numberAt(state, at)),
    },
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
      isBare: start.isBare ?? false,
    };
  });
}

function blendVectors(from: NedVector, to: NedVector, share: number): NedVector {
  return [
    between(from[0], to[0], share),
    between(from[1], to[1], share),
    between(from[2], to[2], share),
  ];
}

function blendPlacements(from: Placement, to: Placement, share: number): Placement {
  return {
    position: blendVectors(from.position, to.position, share),
    attitude: blendAttitude(from.attitude, to.attitude, share),
  };
}

/** What is loose a `share` of the way from `from` to `to`: only what already is at `from`. */
function blendLoose(from: Loose, to: Loose, share: number): Loose {
  const parts = from.parts.map((part, index) => {
    const end = to.parts[index];
    return part === undefined || end === undefined ? part : blendPlacements(part, end, share);
  });
  if (from.load === undefined || to.load === undefined || !from.rope || !to.rope) {
    return { parts };
  }
  const [top, end] = from.rope;
  return {
    rope: [blendVectors(top, to.rope[0], share), blendVectors(end, to.rope[1], share)],
    load: blendPlacements(from.load, to.load, share),
    parts,
  };
}

function blendNumbers(
  from: readonly number[],
  to: readonly number[],
  share: number,
): readonly number[] {
  return to.map((end, index) => between(from[index] ?? end, end, share));
}

function blendAir(from: Air, to: Air, share: number): Air {
  return {
    windMS: blendVectors(from.windMS, to.windMS, share),
    velocityMS: blendVectors(from.velocityMS, to.velocityMS, share),
    crossedM: blendNumbers(from.crossedM, to.crossedM, share),
    thrustsN: blendNumbers(from.thrustsN, to.thrustsN, share),
  };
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
    ...blendPlacements(from, to, share),
    rotors: blendRotors(from.rotors, to.rotors, share),
    surfaces: blendNumbers(from.surfaces, to.surfaces, share),
    loose: blendLoose(from.loose, to.loose, share),
    air: blendAir(from.air, to.air, share),
  };
}
