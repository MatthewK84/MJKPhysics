/** On the vehicle's nose, turning with it: first-person view. */
import { Quaternion, Vector3 } from 'three/webgpu';

import type { AirframeShape } from '../airframe/shape.ts';
import { toRenderPosition } from '../frames.ts';
import type { CameraKind } from './view.ts';

/** From the picture's left to its right, in degrees. */
const ACROSS_DEG = 90;
const DEG = Math.PI / 180;

/** Where a camera sits on the vehicle: on the upper edge of the body's front. No file says yet. */
export function mountOf({ body: { center, size } }: Pick<AirframeShape, 'body'>): Vector3 {
  const [forward, right, down] = center;
  return new Vector3(...toRenderPosition([forward + size[0] / 2, right, down - size[2] / 2]));
}

/** The angle from bottom to top of a picture `acrossDeg` wide, in degrees. */
export function fovFor(acrossDeg: number, aspect: number): number {
  return (2 * Math.atan(Math.tan((acrossDeg / 2) * DEG) / aspect)) / DEG;
}

/** A camera tilted up by `tiltDeg` from the vehicle's forward axis. It has nothing to remember. */
export function fpv(tiltDeg: number): CameraKind<null> {
  const tilt = new Quaternion().setFromAxisAngle(new Vector3(1, 0, 0), tiltDeg * DEG);
  return {
    start: () => null,
    step: () => null,
    view: (_, { place, attitude, mount }, aspect) => ({
      position: mount.clone().applyQuaternion(attitude).add(place),
      attitude: attitude.clone().multiply(tilt),
      fovDeg: fovFor(ACROSS_DEG, aspect),
    }),
  };
}
