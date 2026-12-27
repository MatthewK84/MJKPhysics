/** Where each shadow map ends, measured from the camera. */

/**
 * The ends in `endsM`, in meters, as shares of `farM`, the farthest distance with shadows: the form
 * three.js takes. Each map has the same number of points, so a nearer end makes sharper shadows.
 */
export function cascadeShares(endsM: readonly number[], farM: number): readonly number[] {
  return endsM.map((end) => Math.min(end / farM, 1));
}
