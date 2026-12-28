/** The wash of an aircraft in a flight (#63, #67). */
import type { AirframeShape } from '../airframe/shape.ts';
import { turned } from '../airframe/vectors.ts';
import type { Pose } from '../interpolate.ts';
import type { GroundHeight } from '../terrain/land.ts';
import { washOf } from './wash.ts';
import type { Wash } from './wash.ts';

/** The air that the rotors of an aircraft of `shape` at `pose` drive over the ground. */
export function washUnder(shape: AirframeShape, pose: Pose, groundM: GroundHeight): Wash {
  const { attitude, position, air } = pose;
  const [north, east, down] = position;
  let [pushN, areaM2] = [0, 0];
  for (const { radiusM, rotors } of shape.propellers) {
    for (const { index, axis } of rotors) {
      const thrustN = air.thrustsN[index] ?? Number.NaN;
      // Thrust points away from the air it drives: up is less than 0.
      const upN = -turned(attitude, axis)[2] * thrustN;
      pushN += upN > 0 ? upN : 0;
      areaM2 += Math.PI * radiusM ** 2;
    }
  }
  const { windMS, velocityMS } = air;
  return washOf({
    at: [north, east],
    heightM: -down - groundM(north, east),
    pushN,
    areaM2,
    pastMS: [windMS[0] - velocityMS[0], windMS[1] - velocityMS[1]],
  });
}
