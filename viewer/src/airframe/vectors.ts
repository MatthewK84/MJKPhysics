/** Sums on vectors in the engine's axes. */
import type { NedQuaternion, NedVector } from '../frames.ts';

export function dot(a: NedVector, b: NedVector): number {
  return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

export function cross(a: NedVector, b: NedVector): NedVector {
  return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
}

/** The point `distance` from `from` along `direction`. */
export function moved(from: NedVector, direction: NedVector, distance: number): NedVector {
  return [
    from[0] + direction[0] * distance,
    from[1] + direction[1] * distance,
    from[2] + direction[2] * distance,
  ];
}

export function minus(a: NedVector, b: NedVector): NedVector {
  return moved(a, b, -1);
}

/** A direction in body axes on the world's, for a body of this attitude. */
export function turned([w, x, y, z]: NedQuaternion, direction: NedVector): NedVector {
  const axis: NedVector = [x, y, z];
  const twice = moved([0, 0, 0], cross(axis, direction), 2);
  return moved(moved(direction, twice, w), cross(axis, twice), 1);
}
