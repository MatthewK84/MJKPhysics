/**
 * From one camera to the next without a jump (#38).
 *
 * At a switch, the difference between the view on the screen and the new camera's view is taken, and
 * how fast it changes. A spring then brings it to zero. The view stays where it was and keeps its
 * speed at the switch, even if the switch before is not over or both cameras are moving.
 */
import { Quaternion, Vector3 } from 'three/webgpu';

import { atRest, pointSpringStep, springStep } from './spring.ts';
import type { PointSpring, Spring } from './spring.ts';
import type { View } from './view.ts';

/** In 1/s. After a second, 0.3% of the difference is left. */
const RATE = 8;
const ZERO = new Vector3();

/** What is left between a camera's view and the one on the screen. */
export interface Offset {
  readonly position: PointSpring;
  /** About the axis of the vector, by its length in radians. */
  readonly turn: PointSpring;
  readonly fovDeg: Spring;
  readonly bend: Spring;
}

export const NO_OFFSET: Offset = {
  position: atRest(ZERO),
  turn: atRest(ZERO),
  fovDeg: { value: 0, speed: 0 },
  bend: { value: 0, speed: 0 },
};

/** Two pictures in a row. */
export interface Pair {
  readonly before: View;
  readonly now: View;
}

/** The turn from `from` to `to`, by at most half a circle. */
function turnBetween(from: Quaternion, to: Quaternion): Vector3 {
  const { x, y, z, w } = to.clone().multiply(from.clone().invert());
  const sine = Math.hypot(x, y, z);
  if (sine === 0) {
    return new Vector3();
  }
  const angle = 2 * Math.atan2(sine, Math.abs(w));
  return new Vector3(x, y, z).multiplyScalar(((w < 0 ? -1 : 1) * angle) / sine);
}

/** The same turn as `turn` the other way around, if that is nearer to `other`. */
function nearestTo(other: Vector3, turn: Vector3): Vector3 {
  const angle = turn.length();
  if (angle === 0) {
    return turn;
  }
  const around = turn.clone().multiplyScalar((angle - 2 * Math.PI) / angle);
  return around.distanceTo(other) < turn.distanceTo(other) ? around : turn;
}

function moving(before: Vector3, now: Vector3, dtS: number): PointSpring {
  const speed = dtS > 0 ? now.clone().sub(before).divideScalar(dtS) : new Vector3();
  return { value: now, speed };
}

/** What to add to a camera's views so that `shown` goes on as it was, `dtS` between two pictures. */
export function offsetBetween(shown: Pair, camera: Pair, dtS: number): Offset {
  const position = (of: 'before' | 'now'): Vector3 =>
    shown[of].position.clone().sub(camera[of].position);
  const changing = (part: 'fovDeg' | 'bend'): Spring => {
    const value = shown.now[part] - camera.now[part];
    const before = shown.before[part] - camera.before[part];
    return { value, speed: dtS > 0 ? (value - before) / dtS : 0 };
  };
  const turn = turnBetween(camera.now.attitude, shown.now.attitude);
  const turnBefore = turnBetween(camera.before.attitude, shown.before.attitude);
  return {
    position: moving(position('before'), position('now'), dtS),
    turn: moving(nearestTo(turn, turnBefore), turn, dtS),
    fovDeg: changing('fovDeg'),
    bend: changing('bend'),
  };
}

/** The offset `dtS` later. */
export function fade({ position, turn, fovDeg, bend }: Offset, dtS: number): Offset {
  return {
    position: pointSpringStep(position, ZERO, ZERO, RATE, dtS),
    turn: pointSpringStep(turn, ZERO, ZERO, RATE, dtS),
    fovDeg: springStep(fovDeg, 0, 0, RATE, dtS),
    bend: springStep(bend, 0, 0, RATE, dtS),
  };
}

/** A camera's view with what is left of the view before. */
export function shifted(view: View, { position, turn, fovDeg, bend }: Offset): View {
  const angle = turn.value.length();
  const rest = new Quaternion();
  if (angle > 0) {
    rest.setFromAxisAngle(turn.value.clone().divideScalar(angle), angle);
  }
  return {
    position: view.position.clone().add(position.value),
    attitude: rest.multiply(view.attitude),
    fovDeg: view.fovDeg + fovDeg.value,
    bend: view.bend + bend.value,
  };
}
