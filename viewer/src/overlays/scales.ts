/** How long the arrows are: one round scale for each quantity, fixed for a vehicle (#41). */
import { hasWings, spanM } from '../airframe/shape.ts';
import type { AirframeShape } from '../airframe/shape.ts';
import { roundStep } from '../plots/range.ts';

const GRAVITY_M_S2 = 9.8;
/** Drag is a small part of the weight at the speeds that the examples fly, and so is a moment. */
const SMALL_PART = 20;
/** The speed whose arrow is about as long as the vehicle is wide, in m/s. */
const USUAL_SPEED_M_S = 2.5;
/** The same for an aircraft with wings, which must fly to stay up. */
const USUAL_WING_SPEED_M_S = 20;

/** What an arrow of 1 m stands for, in newtons, newton meters and meters a second. */
export interface Scales {
  readonly force: number;
  readonly drag: number;
  readonly moment: number;
  readonly velocity: number;
}

/** The scales with which the usual arrows of a vehicle of `shape` are up to its own size. */
export function scalesOf(shape: AirframeShape): Scales {
  const span = spanM(shape);
  const weight = shape.massKg * GRAVITY_M_S2;
  return {
    force: roundStep(weight / span),
    drag: roundStep(weight / SMALL_PART / span),
    // The weight, half a span from the center.
    moment: roundStep(weight / 2 / SMALL_PART),
    velocity: roundStep((hasWings(shape) ? USUAL_WING_SPEED_M_S : USUAL_SPEED_M_S) / span),
  };
}
