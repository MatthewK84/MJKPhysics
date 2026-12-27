/**
 * Solids for an airframe's small parts: plates with holes, turned parts and wires.
 *
 * Places are in body axes and the geometry is on the screen's. Texture coordinates are in meters, as
 * those of the plainer solids are.
 */
import {
  BufferAttribute,
  CatmullRomCurve3,
  ExtrudeGeometry,
  LatheGeometry,
  Path,
  Quaternion,
  Shape,
  ShapeUtils,
  TubeGeometry,
  Vector2,
  Vector3,
} from 'three/webgpu';
import type { BufferGeometry } from 'three/webgpu';

import { toRenderPosition } from '../../frames.ts';
import type { NedVector } from '../../frames.ts';
import type { Box } from '../shape.ts';

/** A point of an outline seen from above: forward and right. */
export type PlanPoint = readonly [forward: number, right: number];

/** A point of a turned part's outline: along its axis, and out from it. */
export type ProfilePoint = readonly [along: number, radius: number];

const UP = new Vector3(0, 1, 0);
/** Lines in a quarter of a rounded corner. */
const CORNER_LINES = 4;
/** Sides of a wire, and pieces between two of the points it passes. */
const WIRE = { sides: 6, pieces: 5 } as const;

/** `geometry` with a list of its corners, which every other solid has and a merge needs. */
function listed(geometry: BufferGeometry): BufferGeometry {
  if (geometry.getIndex() !== null) {
    return geometry;
  }
  const { count } = geometry.getAttribute('position');
  return geometry.setIndex(
    new BufferAttribute(
      Uint32Array.from({ length: count }, (_, at) => at),
      1,
    ),
  );
}

/** A circle around `center`. */
export function circle(
  [forward, right]: PlanPoint,
  radiusM: number,
  points = 16,
): readonly PlanPoint[] {
  return Array.from({ length: points }, (_, point): PlanPoint => {
    const angle = (2 * Math.PI * point) / points;
    return [forward + radiusM * Math.cos(angle), right + radiusM * Math.sin(angle)];
  });
}

/** A rectangle around `center` with corners of `cornerM` radius. */
export function rectangle(
  [forward, right]: PlanPoint,
  [length, width]: PlanPoint,
  cornerM: number,
): readonly PlanPoint[] {
  const signs = [
    [1, 1],
    [-1, 1],
    [-1, -1],
    [1, -1],
  ] as const;
  return signs.flatMap(([ahead, beside], quarter) =>
    Array.from({ length: CORNER_LINES + 1 }, (_, line): PlanPoint => {
      const angle = (Math.PI / 2) * (quarter + line / CORNER_LINES);
      return [
        forward + ahead * (length / 2 - cornerM) + cornerM * Math.cos(angle),
        right + beside * (width / 2 - cornerM) + cornerM * Math.sin(angle),
      ];
    }),
  );
}

/** A flat part cut from a sheet. */
export interface Sheet {
  readonly outline: readonly PlanPoint[];
  readonly holes?: readonly (readonly PlanPoint[])[];
  /** Where its middle is, down from the body axes' origin. */
  readonly down: number;
  readonly thicknessM: number;
  /** How much of each edge is broken off. */
  readonly edgeM?: number;
}

/** `points` in the sheet's own plane, counterclockwise as an outline or clockwise as a hole. */
function flat(points: readonly PlanPoint[], isHole: boolean): Vector2[] {
  const around = points.map(([forward, right]) => new Vector2(right, forward));
  return ShapeUtils.isClockWise(around) === isHole ? around : around.reverse();
}

/** A level plate. Its outline and holes may run either way around. */
export function plate({ outline, holes = [], down, thicknessM, edgeM = 0 }: Sheet): BufferGeometry {
  const shape = new Shape(flat(outline, false));
  shape.holes = holes.map((hole) => new Path(flat(hole, true)));
  const solid = new ExtrudeGeometry(shape, {
    depth: thicknessM - 2 * edgeM,
    bevelEnabled: edgeM > 0,
    bevelThickness: edgeM,
    bevelSize: edgeM,
    bevelOffset: -edgeM,
    bevelSegments: 2,
  });
  // The sheet is made in right and forward, thickened toward the eye: lay it down, its top up.
  return listed(
    solid
      .translate(0, 0, edgeM - thicknessM / 2)
      .rotateX(-Math.PI / 2)
      .translate(0, -down, 0),
  );
}

/** A box with rounded upright corners and broken edges. */
export function roundedBlock({ center, size }: Box, cornerM: number, edgeM = 0): BufferGeometry {
  const [forward, right, down] = center;
  const [length, width, height] = size;
  return plate({
    outline: rectangle([forward, right], [length, width], cornerM),
    down,
    thicknessM: height,
    edgeM,
  });
}

/** A part turned on a lathe: `profile` around `axis`, from `at`. */
export function turnedPart(
  at: NedVector,
  axis: NedVector,
  profile: readonly ProfilePoint[],
  segments = 24,
): BufferGeometry {
  const outline = profile.map(([along, radius]) => new Vector2(radius, along));
  const turn = new Quaternion().setFromUnitVectors(UP, new Vector3(...toRenderPosition(axis)));
  return new LatheGeometry(outline, segments)
    .applyQuaternion(turn)
    .translate(...toRenderPosition(at));
}

/** A closed drum with broken edges, `heightM` along `axis` from `at`. */
export function drum(
  at: NedVector,
  axis: NedVector,
  heightM: number,
  radiusM: number,
  segments = 24,
): BufferGeometry {
  const edge = 0.08 * Math.min(heightM, radiusM);
  return turnedPart(
    at,
    axis,
    [
      [0, 0],
      [0, radiusM - edge],
      [edge, radiusM],
      [heightM - edge, radiusM],
      [heightM, radiusM - edge],
      [heightM, 0],
    ],
    segments,
  );
}

/** A wire through `points`. */
export function wire(points: readonly NedVector[], radiusM: number): BufferGeometry {
  const path = new CatmullRomCurve3(points.map((point) => new Vector3(...toRenderPosition(point))));
  return new TubeGeometry(path, WIRE.pieces * (points.length - 1), radiusM, WIRE.sides);
}

const NORTH = new Vector3(0, 0, -1);

/** `geometry`, made around the origin and pointing forward, with its origin at `from` and pointing to `to`. */
export function placedAlong(
  geometry: BufferGeometry,
  from: NedVector,
  to: NedVector,
): BufferGeometry {
  const start = new Vector3(...toRenderPosition(from));
  const along = new Vector3(...toRenderPosition(to)).sub(start).normalize();
  return geometry
    .applyQuaternion(new Quaternion().setFromUnitVectors(NORTH, along))
    .translate(start.x, start.y, start.z);
}
