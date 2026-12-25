/**
 * Where a control surface points at an angle, from the engine's numbers alone (#52).
 *
 * The scene turns a mesh, and this turns a line. An overlay draws the line over the mesh, so the eye can
 * check one against the other, as a test does.
 */
import type { AirframeShape, SurfaceShape } from '../airframe/shape.ts';
import { cross, dot, minus, moved } from '../airframe/vectors.ts';
import type { NedVector } from '../frames.ts';

export interface SurfaceLine {
  /** On the hinge, beside the middle of the surface's trailing edge. Body axes. */
  readonly start: NedVector;
  /** From there to the middle of the trailing edge, in meters. */
  readonly chordM: number;
  /** The direction from `start` to the trailing edge, of length 1, at an angle in radians. */
  readonly toward: (angleRad: number) => NedVector;
}

/** The middle of the trailing edge of the surface with this `index`, at an angle of 0. */
function trailingMiddle({ wings }: AirframeShape, index: number): NedVector | undefined {
  const edges = wings
    .flatMap(({ strips }) => strips)
    .filter(({ flap }) => flap?.surface === index)
    .flatMap(({ ends }) => ends.map(({ leadingEdge, aft }) => moved(leadingEdge, aft, 1)));
  return edges.length === 0
    ? undefined
    : edges.reduce<NedVector>((sum, edge) => moved(sum, edge, 1 / edges.length), [0, 0, 0]);
}

/** The line of `surface`; undefined if no wing has it. */
export function surfaceLine(shape: AirframeShape, surface: SurfaceShape): SurfaceLine | undefined {
  const { index, hinge, axis } = surface;
  const middle = trailingMiddle(shape, index);
  if (middle === undefined) {
    return undefined;
  }
  const start = moved(hinge, axis, dot(minus(middle, hinge), axis));
  const back = minus(middle, start);
  const chordM = Math.hypot(...back);
  const aside = cross(axis, back);
  return {
    start,
    chordM,
    toward: (angleRad) =>
      moved(
        moved([0, 0, 0], back, Math.cos(angleRad) / chordM),
        aside,
        Math.sin(angleRad) / chordM,
      ),
  };
}
