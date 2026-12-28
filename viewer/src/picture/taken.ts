/** What a camera's settings do to one picture: how far things smear, and how far they are out of focus (#66). */
import { farBlur } from '../light/camera.ts';
import type { PhysicalCamera } from '../light/camera.ts';

/** What each picture is taken with. */
export interface Taken {
  /** How long the shutter was open, over the time since the picture before; 0 if nothing moved on. */
  readonly motionShare: number;
  /** The distance that is sharp, in meters. */
  readonly focusM: number;
  /** How wide a point infinitely far away becomes, as a share of the picture's height. */
  readonly farBlur: number;
}

/** A picture of a moment, sharp all over. */
export const SHARP: Taken = { motionShare: 0, focusM: 1, farBlur: 0 };

/** After a longer pause than this, in seconds, the picture before says nothing about how things move. */
const LONGEST_S = 0.25;

/** A camera that sees `fovDeg` from the bottom of its picture to the top. */
export interface Lens {
  readonly fovDeg: number;
  /**
   * Whether it is as small as those on aircraft. Their lenses are a few millimeters long, so that everything
   * from half a meter away is in focus.
   */
  readonly isTiny: boolean;
}

/** The picture that `camera` takes `sinceS` of the flight's time after the one before. */
export function takenBy(camera: PhysicalCamera, { fovDeg, isTiny }: Lens, sinceS: number): Taken {
  const goesOn = sinceS > 0 && sinceS <= LONGEST_S;
  return {
    motionShare: goesOn ? camera.shutterS / sinceS : 0,
    focusM: camera.focusM,
    farBlur: isTiny ? 0 : farBlur(camera, fovDeg),
  };
}
