/** Behind the vehicle, turning with it, on a spring. */
import { Quaternion, Vector3 } from 'three/webgpu';

import { toRenderPosition } from '../frames.ts';
import { atRest, pointSpringStep } from './spring.ts';
import type { PointSpring } from './spring.ts';
import { USUAL_LENS, aboveGround, lookingAt } from './view.ts';
import type { CameraKind, Subject } from './view.ts';

/**
 * From the vehicle to the camera, in spans of the vehicle, for a vehicle that heads north: behind, to
 * the left and up, with the sky in view. A large and a small vehicle look equally big.
 */
const OFFSET = new Vector3(...toRenderPosition([-2.5, -1.15, -0.8]));
/** In 1/s. At 5 m/s the camera falls back by 1 m. */
const RATE = 10;
/** With less of its nose than this toward the horizon, a vehicle has no heading to speak of. */
const LEVEL_ENOUGH = 0.1;
const UP = new Vector3(0, 1, 0);

interface Chase {
  readonly spring: PointSpring;
  /** Where the spring pulls to. */
  readonly goal: Vector3;
  /** About the vertical, counterclockwise from north. */
  readonly headingRad: number;
}

/** The heading of a vehicle, or `last` while its nose points almost straight up or down. */
export function headingOf(attitude: Quaternion, last: number): number {
  const nose = new Vector3(0, 0, -1).applyQuaternion(attitude);
  return Math.hypot(nose.x, nose.z) < LEVEL_ENOUGH ? last : Math.atan2(-nose.x, -nose.z);
}

function goalOf({ place, spanM }: Subject, headingRad: number): Vector3 {
  return OFFSET.clone().multiplyScalar(spanM).applyAxisAngle(UP, headingRad).add(place);
}

export const chase: CameraKind<Chase> = {
  start: (subject) => {
    const headingRad = headingOf(subject.attitude, 0);
    const goal = goalOf(subject, headingRad);
    return { spring: atRest(goal), goal, headingRad };
  },
  step: ({ spring, goal, headingRad }, { subject, dtS }) => {
    const heading = headingOf(subject.attitude, headingRad);
    const next = goalOf(subject, heading);
    return {
      spring: pointSpringStep(spring, goal, next, RATE, dtS),
      goal: next,
      headingRad: heading,
    };
  },
  view: ({ spring }, { place, groundM }) => {
    const position = aboveGround(spring.value, groundM);
    return { position, attitude: lookingAt(position, place), ...USUAL_LENS };
  },
};
