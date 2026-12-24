/** A person on the ground who keeps the vehicle in view and zooms in on it. */
import { Vector3 } from 'three/webgpu';

import { toRenderPosition } from '../frames.ts';
import { atRest, pointSpringStep } from './spring.ts';
import type { PointSpring } from './spring.ts';
import { USUAL_LENS, lookingAt } from './view.ts';
import type { CameraKind } from './view.ts';

/** 8 m southwest of the start, with eyes 1.7 m above the ground. */
const EYES = new Vector3(...toRenderPosition([-5.66, -5.66, -1.7]));
/** How closely the eyes follow, in 1/s. */
const RATE = 8;
/** The picture's height, in spans of the vehicle, unless that is more than a usual lens sees. */
const HEIGHT_SPANS = 5;
/** As a long telephoto lens; a small vehicle far away stays small. */
const NARROWEST_DEG = 2;

interface Observer {
  /** The point in the middle of the picture. */
  readonly aim: PointSpring;
  /** Where the vehicle was. */
  readonly goal: Vector3;
}

export const observer: CameraKind<Observer> = {
  start: ({ place }) => ({ aim: atRest(place.clone()), goal: place.clone() }),
  step: ({ aim, goal }, { subject: { place }, dtS }) => ({
    aim: pointSpringStep(aim, goal, place, RATE, dtS),
    goal: place.clone(),
  }),
  view: ({ aim }, { spanM }) => {
    const half = Math.atan((HEIGHT_SPANS * spanM) / 2 / EYES.distanceTo(aim.value));
    const fovDeg = Math.min(Math.max((2 * half * 180) / Math.PI, NARROWEST_DEG), USUAL_LENS.fovDeg);
    return { position: EYES.clone(), attitude: lookingAt(EYES, aim.value), fovDeg, bend: 0 };
  },
};
