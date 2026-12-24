/**
 * How a lens projects what it sees, from an ordinary lens to a fisheye (#38).
 *
 * An ordinary lens keeps straight lines straight: something at the angle t from the middle is
 * tan(t) away from it, in focal lengths. An ideal fisheye puts it t away. One formula holds both and
 * everything between, so a picture can go from one to the other without a switch.
 */

/** A straightness of exactly 0 divides by 0; at this one the two differ by 0.004% at the corner. */
const LEAST_STRAIGHTNESS = 0.01;

/** The k of Eq. (CAM-3) for a lens with this `bend`: 0 is an ordinary lens, 1 a fisheye. */
export function straightness(bend: number): number {
  return Math.min(Math.max(1 - bend, LEAST_STRAIGHTNESS), 1);
}

/** How far from the middle a lens of straightness `k` puts the angle `rad`: Eq. (CAM-3). */
export function lensRadius(rad: number, k: number): number {
  return Math.tan(k * rad) / k;
}

/** The angle that such a lens puts `radius` from the middle. */
export function lensAngle(radius: number, k: number): number {
  return Math.atan(k * radius) / k;
}

/** The light that reaches the sensor there, over that in the middle: Eq. (CAM-4). */
export function lensLight(rad: number, k: number): number {
  const radius = lensRadius(rad, k);
  return radius === 0 ? 1 : (Math.cos(rad) * Math.sin(rad)) / (radius * (1 + (k * radius) ** 2));
}

/** The angle from bottom to top of a picture that sees `acrossDeg` from left to right, in degrees. */
export function fovFor(acrossDeg: number, aspect: number, k: number): number {
  const half = (acrossDeg * Math.PI) / 360;
  return (lensAngle(lensRadius(half, k) / aspect, k) * 360) / Math.PI;
}

/** The two pictures of a bent lens, in focal lengths from the middle to the upper edge. */
export interface Frame {
  /** The picture to show. */
  readonly shown: number;
  /** The straight picture that has everything in it, corners included. */
  readonly drawn: number;
}

/**
 * The widest angle a corner may have. A straight picture grows without end toward 90 degrees, which
 * a fisheye's corners would pass in a window that is higher than it is wide.
 */
const WIDEST_RAD = (75 * Math.PI) / 180;

/** The frame for `fovDeg` from bottom to top, or for less if the corners would be too far out. */
export function frameOf(fovDeg: number, aspect: number, k: number): Frame {
  const diagonal = Math.hypot(aspect, 1);
  const asked = lensRadius((fovDeg * Math.PI) / 360, k);
  const shown = Math.min(asked, lensRadius(WIDEST_RAD, k) / diagonal);
  const corner = shown * diagonal;
  // The corner is stretched the most, so what holds it holds all.
  return { shown, drawn: (shown * Math.tan(lensAngle(corner, k))) / corner };
}
