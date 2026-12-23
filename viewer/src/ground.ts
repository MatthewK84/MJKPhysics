/**
 * The ground: a grid of 1 m squares at height 0, with stronger lines through the start.
 *
 * Each line is made of 1 m pieces. Some graphics drivers, the software one that CI draws with
 * among them, drop a line whose far end is behind the camera, which would clear the ground nearby.
 */
import {
  BufferGeometry,
  Float32BufferAttribute,
  LineBasicNodeMaterial,
  LineSegments,
} from 'three/webgpu';
import type { Color } from 'three/webgpu';

import { toRenderPosition } from './frames.ts';

/** From the start to the grid's edge, in meters: beyond where the scene fades out. */
const REACH_M = 60;

/** The places of the pieces of the lines `offsets` meters from the start, both ways across. */
function linePoints(offsets: readonly number[]): number[] {
  const starts = Array.from({ length: 2 * REACH_M }, (_, index) => index - REACH_M);
  return offsets.flatMap((offset) =>
    starts.flatMap((start) => [
      ...toRenderPosition([start, offset, 0]),
      ...toRenderPosition([start + 1, offset, 0]),
      ...toRenderPosition([offset, start, 0]),
      ...toRenderPosition([offset, start + 1, 0]),
    ]),
  );
}

function lines(offsets: readonly number[], color: Color): LineSegments {
  const geometry = new BufferGeometry();
  geometry.setAttribute('position', new Float32BufferAttribute(linePoints(offsets), 3));
  return new LineSegments(geometry, new LineBasicNodeMaterial({ color }));
}

/** Builds the grid: `axis` colors the north and east lines through the start. */
export function buildGround(grid: Color, axis: Color): readonly [LineSegments, LineSegments] {
  const offsets = Array.from({ length: 2 * REACH_M + 1 }, (_, index) => index - REACH_M);
  return [
    lines(
      offsets.filter((offset) => offset !== 0),
      grid,
    ),
    lines([0], axis),
  ];
}
