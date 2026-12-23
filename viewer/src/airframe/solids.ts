/**
 * The solids an airframe is built from.
 *
 * Places are in body axes; the geometry is on the screen's. Texture coordinates are in meters, so
 * a woven or printed pattern has the same size on every part.
 */
import { BoxGeometry, CylinderGeometry, Quaternion, Vector2, Vector3 } from 'three/webgpu';
import type { BufferGeometry } from 'three/webgpu';

import { toRenderPosition } from '../frames.ts';
import type { NedVector } from '../frames.ts';
import type { Box } from './shape.ts';

const SEGMENTS = 20;
/** Corners on each side of a box. */
const CORNERS = 4;
const UP = new Vector3(0, 1, 0);
const NORTH = new Vector3(0, 0, -1);

function onScreen(place: NedVector): Vector3 {
  return new Vector3(...toRenderPosition(place));
}

/** Multiplies each texture coordinate by the size in meters that `sizeAt` gives its corner. */
function measured(geometry: BufferGeometry, sizeAt: (corner: number) => Vector2): BufferGeometry {
  const uv = geometry.getAttribute('uv');
  for (let corner = 0; corner < uv.count; corner += 1) {
    const size = sizeAt(corner);
    uv.setXY(corner, uv.getX(corner) * size.x, uv.getY(corner) * size.y);
  }
  return geometry;
}

/** A box around the screen's origin: `width` to the right, `height` up and `depth` back. */
function boxGeometry(width: number, height: number, depth: number): BufferGeometry {
  // three.js lists the sides as right, left, top, bottom, back and front.
  const sides = [
    new Vector2(depth, height),
    new Vector2(width, depth),
    new Vector2(width, height),
  ] as const;
  return measured(
    new BoxGeometry(width, height, depth),
    (corner) => sides[Math.floor(corner / (2 * CORNERS))] ?? sides[0],
  );
}

export function block({ center, size: [length, width, height] }: Box): BufferGeometry {
  return boxGeometry(width, height, length).translate(...toRenderPosition(center));
}

/** A bar from `from` to `to`, flat side up. */
export function bar(
  from: NedVector,
  to: NedVector,
  widthM: number,
  heightM: number,
): BufferGeometry {
  const start = onScreen(from);
  const along = onScreen(to).sub(start);
  const turn = new Quaternion().setFromUnitVectors(NORTH, along.clone().normalize());
  return boxGeometry(widthM, heightM, along.length())
    .applyQuaternion(turn)
    .translate(...start.addScaledVector(along, 0.5).toArray());
}

/** A round rod from `from` to `to`, whose radius may change on the way. */
export function rod(
  from: NedVector,
  to: NedVector,
  radiusM: number,
  endRadiusM = radiusM,
): BufferGeometry {
  const start = onScreen(from);
  const along = onScreen(to).sub(start);
  const height = along.length();
  const around = new Vector2(2 * Math.PI * radiusM, height);
  const turn = new Quaternion().setFromUnitVectors(UP, along.clone().normalize());
  return measured(new CylinderGeometry(endRadiusM, radiusM, height, SEGMENTS), () => around)
    .applyQuaternion(turn)
    .translate(...start.addScaledVector(along, 0.5).toArray());
}

/** The point `distance` from `from` along `direction`. */
export function moved(from: NedVector, direction: NedVector, distance: number): NedVector {
  return [
    from[0] + direction[0] * distance,
    from[1] + direction[1] * distance,
    from[2] + direction[2] * distance,
  ];
}

/** The point a share `share` of the way from `from` to `to`. */
export function between(from: NedVector, to: NedVector, share: number): NedVector {
  return moved(from, [to[0] - from[0], to[1] - from[1], to[2] - from[2]], share);
}
