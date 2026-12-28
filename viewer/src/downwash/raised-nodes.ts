/** The formulas of `raised.ts` for the graphics card (#67). */
import { float, max, min, pow } from 'three/tsl';
import type { Node } from 'three/webgpu';

import { DENSITY, GRAVITY, SOIL, WATER, WIDEST } from './raised.ts';
import { WALL_JET } from './wash.ts';

type Float = Node<'float'>;

/** As `dustRate`. */
export function dustRateNode(speedMS: Float): Float {
  const sheared = max(speedMS.mul(SOIL.sheared), 1e-3);
  const least = min(float(SOIL.leastMS).div(sheared), 1);
  const more = least.add(1);
  return sheared
    .mul(sheared)
    .mul(sheared)
    .mul(least.oneMinus())
    .mul(more.mul(more))
    .mul((SOIL.perMeter * SOIL.factor * DENSITY) / GRAVITY);
}

/** As `sprayRate`. */
export function sprayRateNode(speedMS: Float): Float {
  const { leastMS, share } = WATER;
  const beyond = max(speedMS.mul(speedMS).sub(leastMS ** 2), 0);
  return beyond.mul((share * DENSITY) / leastMS);
}

/** As `ringEnd`, but never less than 1. */
export function ringEndNode(peakMS: Float): Float {
  const least = Math.min(SOIL.leastMS / SOIL.sheared, WATER.leastMS);
  const end = pow(max(peakMS.div(least), 1), 1 / WALL_JET.power);
  return min(end, WIDEST);
}

/** As `outM`, for a wash with where it is fastest in `z` and how fast in `w`. */
export function outNode(wash: Node<'vec4'>, from: Float, share: Float, age: Float): Float {
  const power = WALL_JET.power + 1;
  const driven = share.mul(wash.w).mul(pow(wash.z, WALL_JET.power)).mul(age).mul(power);
  return pow(pow(from, power).add(driven), 1 / power);
}
