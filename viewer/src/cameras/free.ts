/** Anywhere: a person looks around with the pointer and flies the camera with the keys. */
import { Euler, Quaternion, Vector3 } from 'three/webgpu';

import { atRest, pointSpringStep } from './spring.ts';
import type { PointSpring } from './spring.ts';
import { USUAL_LENS, aboveGround, lookingAt } from './view.ts';
import type { CameraKind, View } from './view.ts';

/** How fast a held key moves the camera, in meters a second. */
const SPEED_M_S = 4;
/** How quickly it starts and stops, in 1/s. */
const RATE = 12;
/** After a longer wait than this between pictures, in seconds, the camera doesn't leap ahead. */
const LONGEST_STEP_S = 0.1;
const STEEPEST_RAD = (89 * Math.PI) / 180;

interface Free {
  readonly spring: PointSpring;
  /** Where the keys have moved it to; the camera follows on a spring. */
  readonly goal: Vector3;
  /** Counterclockwise from north. */
  readonly yawRad: number;
  /** Up from the horizon. */
  readonly pitchRad: number;
}

function attitudeOf({ yawRad, pitchRad }: Free): Quaternion {
  return new Quaternion().setFromEuler(new Euler(pitchRad, yawRad, 0, 'YXZ'));
}

function startAt(position: Vector3, attitude: Quaternion): Free {
  const ahead = new Vector3(0, 0, -1).applyQuaternion(attitude);
  return {
    spring: atRest(position.clone()),
    goal: position.clone(),
    yawRad: Math.atan2(-ahead.x, -ahead.z),
    pitchRad: Math.asin(Math.max(-1, Math.min(ahead.y, 1))),
  };
}

export const free: CameraKind<Free> = {
  start: ({ place, spanM }) => {
    const position = new Vector3(-2, 1, 4).multiplyScalar(spanM).add(place);
    return startAt(position, lookingAt(position, place));
  },
  startFrom: ({ position, attitude }: View) => startAt(position, attitude),
  step: (state, { subject, steering: { drag, move }, dtS }) => {
    const [right, up, ahead] = move;
    const way = new Vector3(right, 0, -ahead).applyQuaternion(attitudeOf(state));
    way.y += up;
    // Two keys at once are no faster than one.
    const step = way.clampLength(0, 1).multiplyScalar(SPEED_M_S * Math.min(dtS, LONGEST_STEP_S));
    const goal = aboveGround(state.goal.clone().add(step), subject.groundM);
    const pitch = state.pitchRad + drag[1];
    return {
      spring: pointSpringStep(state.spring, state.goal, goal, RATE, dtS),
      goal,
      // The scene follows the pointer.
      yawRad: state.yawRad + drag[0],
      pitchRad: Math.min(Math.max(pitch, -STEEPEST_RAD), STEEPEST_RAD),
    };
  },
  view: (state) => ({
    position: state.spring.value,
    attitude: attitudeOf(state),
    ...USUAL_LENS,
  }),
};
