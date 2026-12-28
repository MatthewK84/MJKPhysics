/** What the colors and the lengths of the drawn loads stand for: round numbers, fixed for an aircraft (#68). */
import { hasWings, rotorsOf, spanM } from '../airframe/shape.ts';
import type { AirframeShape } from '../airframe/shape.ts';
import { roundStep } from '../plots/range.ts';

const GRAVITY_M_S2 = 9.8;
const DENSITY = 1.225;
/** An aircraft on wings needs about this part of its weight as thrust. */
const CRUISE_PART = 0.1;
/** The most loaded sector carries more than the mean one, and a climb more than a hover. */
const PEAK = 2;
/** Its speed, in m/s, in level flight. */
const CRUISE_M_S = 20;
/** The lift of an evenly loaded wing is drawn this part of its span high. */
const LIFT_PART = 0.1;

/** Where the scale of the angle of attack ends, to both sides: about where these wings stall. */
export const MOST_ANGLE_RAD = (15 * Math.PI) / 180;

export interface LoadScales {
  /** The thrust over area with the last color, Pa. */
  readonly pressurePa: number;
  /** The speed of the air with the last color, m/s. */
  readonly speedMS: number;
  /** The lift per meter of span that 1 m of the drawing stands for, N/m. */
  readonly liftNM: number;
}

/** The area of all the disks, m². */
function disksM2(shape: AirframeShape): number {
  const areas = shape.propellers.map(
    ({ radiusM, rotors }) => rotors.length * Math.PI * radiusM ** 2,
  );
  return areas.reduce((sum, area) => sum + area, 0);
}

/** The scales for an aircraft of `shape`. */
export function loadScalesOf(shape: AirframeShape): LoadScales {
  const weight = shape.massKg * GRAVITY_M_S2;
  const onWings = hasWings(shape);
  const thrust = onWings ? CRUISE_PART * weight : weight;
  const pressure = rotorsOf(shape).length === 0 ? 1 : thrust / disksM2(shape);
  // Far below a hovering rotor the air is twice as fast as in its disk.
  const wash = 2 * Math.sqrt(pressure / (2 * DENSITY));
  const span = spanM(shape);
  return {
    pressurePa: roundStep(PEAK * pressure),
    speedMS: roundStep(onWings ? CRUISE_M_S + wash : wash),
    liftNM: roundStep(weight / span / (LIFT_PART * span)),
  };
}
