/** The curve of a rope between its ends: straight when it is taut, a parabola's arc when it is not. */
import { between } from '../airframe/solids.ts';
import { minus, moved } from '../airframe/vectors.ts';
import type { NedVector } from '../frames.ts';
import { groundHeightM } from './shape.ts';
import type { Rise } from './shape.ts';

/** The straight pieces a rope is drawn in. */
export const PIECES = 24;
/** A rope this near its length, over its length, is drawn straight. */
const TAUT = 1e-3;
/** Halvings of the range that the sag is in: to a millionth of the rope's length. */
const HALVINGS = 20;
const DOWN: NedVector = [0, 0, 1];

/** The rope's points when its middle hangs `sagM` below the line between its ends. */
function hanging(top: NedVector, end: NedVector, sagM: number): readonly NedVector[] {
  return Array.from({ length: PIECES + 1 }, (_, index) => {
    const share = index / PIECES;
    return moved(between(top, end, share), DOWN, 4 * sagM * share * (1 - share));
  });
}

function lengthM(points: readonly NedVector[]): number {
  return points
    .slice(1)
    .reduce((sum, point, index) => sum + Math.hypot(...minus(point, points[index] ?? point)), 0);
}

/**
 * The points of a rope `ropeM` long from `top` to `end`, which rests on the ground where it reaches
 * it. The engine knows only the ends of a slack rope, which pulls at nothing: the curve is a drawing.
 */
export function ropeCurve(
  [top, end]: readonly [NedVector, NedVector],
  ropeM: number,
  rise: Rise,
): readonly NedVector[] {
  const isTaut = Math.hypot(...minus(end, top)) >= ropeM * (1 - TAUT);
  let [least, most] = [0, isTaut ? 0 : ropeM];
  for (let halving = 0; !isTaut && halving < HALVINGS; halving += 1) {
    const middle = (least + most) / 2;
    if (lengthM(hanging(top, end, middle)) < ropeM) {
      least = middle;
    } else {
      most = middle;
    }
  }
  return hanging(top, end, least).map(([x, y, z]) => [
    x,
    y,
    Math.min(z, 0 - groundHeightM(rise, [x, y, z])),
  ]);
}
