/** On the vehicle's nose, turning with it: first-person view. */
import { Quaternion, Vector3 } from 'three/webgpu';

import type { AirframeShape } from '../airframe/shape.ts';
import { toRenderPosition } from '../frames.ts';
import { fovFor, straightness } from './lens.ts';
import type { CameraKind } from './view.ts';

/** From the picture's left to its right, in degrees. */
const ACROSS_DEG = { ordinary: 90, fisheye: 120 } as const;
const DEG = Math.PI / 180;

/**
 * Where a camera sits on the vehicle, which no file says yet: on the upper edge of the body's front, or
 * on the tip of the first fuselage's nose.
 */
export function mountOf({ body, fuselages }: Pick<AirframeShape, 'body' | 'fuselages'>): Vector3 {
  const nose = fuselages[0]?.[0];
  if (nose !== undefined) {
    return new Vector3(...toRenderPosition(nose.center));
  }
  const { center, size } = body;
  const [forward, right, down] = center;
  return new Vector3(...toRenderPosition([forward + size[0] / 2, right, down - size[2] / 2]));
}

/** The camera on the vehicle, as the page's address asks for it. */
export interface Mounted {
  /** How far it points up from the vehicle's forward axis, in degrees. */
  readonly tiltDeg: number;
  readonly lens: Lens;
}

export type Lens = keyof typeof ACROSS_DEG;

/** The camera on the vehicle. It has nothing to remember. */
export function fpv({ tiltDeg, lens }: Mounted): CameraKind<null> {
  const tilt = new Quaternion().setFromAxisAngle(new Vector3(1, 0, 0), tiltDeg * DEG);
  const bend = lens === 'fisheye' ? 1 : 0;
  return {
    start: () => null,
    step: () => null,
    view: (_, { place, attitude, mount }, aspect) => ({
      position: mount.clone().applyQuaternion(attitude).add(place),
      attitude: attitude.clone().multiply(tilt),
      fovDeg: fovFor(ACROSS_DEG[lens], aspect, straightness(bend)),
      bend,
    }),
  };
}
