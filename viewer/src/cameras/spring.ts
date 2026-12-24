/**
 * A critically damped spring: the quickest way to follow something without swinging past it (#38).
 *
 * Each step is the exact solution of the spring's equation, not an approximation that depends on how
 * long a step is, so a camera moves the same way at any frame rate.
 */
import { Vector3 } from 'three/webgpu';

/** Something on a spring, and how fast it moves. */
export interface Spring {
  readonly value: number;
  readonly speed: number;
}

/** A point on a spring, and how fast it moves. */
export interface PointSpring {
  readonly value: Vector3;
  readonly speed: Vector3;
}

/**
 * The spring after `dtS` seconds in which what it follows went steadily from `from` to `to`:
 * Eq. (CAM-2), which solves Eq. (CAM-1). A greater `rate`, in 1/s, follows more closely.
 */
export function springStep(
  { value, speed }: Spring,
  from: number,
  to: number,
  rate: number,
  dtS: number,
): Spring {
  if (dtS <= 0) {
    return { value, speed };
  }
  const pace = (to - from) / dtS;
  // Behind something steady, a spring trails by this much.
  const trail = (2 * pace) / rate;
  const away = value - from + trail;
  const push = speed - pace + rate * away;
  const decay = Math.exp(-rate * dtS);
  return {
    value: to - trail + (away + push * dtS) * decay,
    speed: pace + (speed - pace - rate * push * dtS) * decay,
  };
}

/** `springStep` for each axis of a point. */
export function pointSpringStep(
  { value, speed }: PointSpring,
  from: Vector3,
  to: Vector3,
  rate: number,
  dtS: number,
): PointSpring {
  const [x, y, z] = (['x', 'y', 'z'] as const).map((axis) =>
    springStep({ value: value[axis], speed: speed[axis] }, from[axis], to[axis], rate, dtS),
  );
  if (x === undefined || y === undefined || z === undefined) {
    throw new RangeError('a point has three axes');
  }
  return {
    value: new Vector3(x.value, y.value, z.value),
    speed: new Vector3(x.speed, y.speed, z.speed),
  };
}

/** A point at rest at `value`. */
export function atRest(value: Vector3): PointSpring {
  return { value, speed: new Vector3() };
}
