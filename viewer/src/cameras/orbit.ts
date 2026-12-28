/** Around the vehicle, at an angle and distance that a person chooses. */
import { Vector3 } from 'three/webgpu';

import { USUAL_LENS, aboveGround, lookingAt } from './view.ts';
import type { CameraKind } from './view.ts';

const DEG = Math.PI / 180;
/** To begin with: ahead of a vehicle that heads north, to its right and a little above. */
const START = { yawRad: 145 * DEG, pitchRad: 20 * DEG, spans: 3 } as const;
/** Straight above, "level" has no meaning, so the camera stops short of it. */
const STEEPEST_RAD = 85 * DEG;
const [NEAREST_SPANS, FARTHEST_SPANS] = [1, 50];

interface Orbit {
  /** Where the camera is, seen from the vehicle: counterclockwise from south. */
  readonly yawRad: number;
  readonly pitchRad: number;
  /** The distance, in spans of the vehicle. */
  readonly spans: number;
}

function between(value: number, least: number, most: number): number {
  return Math.min(Math.max(value, least), most);
}

export const orbit: CameraKind<Orbit> = {
  start: () => START,
  step: ({ yawRad, pitchRad, spans }, { steering: { drag, zoom } }) => ({
    // The scene follows the pointer.
    yawRad: yawRad - drag[0],
    pitchRad: between(pitchRad + drag[1], -STEEPEST_RAD, STEEPEST_RAD),
    spans: between(spans * Math.exp(zoom), NEAREST_SPANS, FARTHEST_SPANS),
  }),
  view: ({ yawRad, pitchRad, spans }, { place, spanM, groundM }) => {
    const away = new Vector3(
      Math.sin(yawRad) * Math.cos(pitchRad),
      Math.sin(pitchRad),
      Math.cos(yawRad) * Math.cos(pitchRad),
    );
    const position = aboveGround(away.multiplyScalar(spans * spanM).add(place), groundM);
    return { position, attitude: lookingAt(position, place), ...USUAL_LENS };
  },
};
