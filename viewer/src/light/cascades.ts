/** Where each shadow map ends, measured from the camera. */

/**
 * The farthest distance each shadow map covers, in meters. Each has the same number of points, so
 * a nearer end makes sharper shadows. The first covers a vehicle that the camera follows and the
 * ground just under it.
 */
export const CASCADE_ENDS_M = [8, 40, 300] as const;

/** The ends as shares of `farM`, the farthest distance with shadows: the form three.js takes. */
export function cascadeShares(farM: number): readonly number[] {
  return CASCADE_ENDS_M.map((end) => Math.min(end / farM, 1));
}
