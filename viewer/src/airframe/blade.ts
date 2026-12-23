/**
 * A propeller's blades, lofted through the stations that blade element theory flies (#36).
 *
 * The propeller lies around the screen's origin with its thrust upward and its first blade to the
 * right. Each station is the airfoil's outline at the station's chord, turned by its twist about
 * the quarter chord.
 */
import { BufferGeometry, CylinderGeometry, Float32BufferAttribute } from 'three/webgpu';
import { mergeGeometries } from 'three/addons/utils/BufferGeometryUtils.js';

import type { RenderVector } from '../frames.ts';
import type { BladeStation, PropellerShape, SectionPoint, Spin } from './shape.ts';

/** The hub's radius and height, over the tip radius. */
export const HUB = { radius: 0.07, height: 0.09 } as const;
/** Where the blade starts, inside the hub, over the tip radius. */
const ROOT_RATIO = 0.03;
const HUB_SEGMENTS = 24;
/** Of the chord, from the leading edge: where blade element theory puts a section's forces. */
const QUARTER_CHORD = 0.25;

/** A point of the blade's surface, on the screen's axes. */
export function bladePoint(
  { radiusRatio, chordRatio, twistRad }: BladeStation,
  [aft, up]: SectionPoint,
  radiusM: number,
  spin: Spin,
): RenderVector {
  const chordM = chordRatio * radiusM;
  const ahead = (QUARTER_CHORD - aft) * chordM;
  const above = up * chordM;
  const forward = ahead * Math.cos(twistRad) - above * Math.sin(twistRad);
  const height = ahead * Math.sin(twistRad) + above * Math.cos(twistRad);
  // Seen from above, a blade on the right moves away counterclockwise, and nearer clockwise.
  return [radiusRatio * radiusM, height, spin === 'ccw' ? -forward : forward];
}

/** The two triangles between points `a` and `a + 1` of one ring and the next, facing outward. */
function facet(a: number, ring: number, spin: Spin): readonly number[] {
  const [b, c, d] = [a + 1, a + ring, a + ring + 1];
  return spin === 'ccw' ? [a, c, b, b, c, d] : [a, b, c, b, d, c];
}

/** The tip's flat end: a fan from its first point. */
function tip(first: number, ring: number, spin: Spin): readonly number[] {
  return Array.from({ length: ring - 2 }, (_, point) => {
    const [b, c] = [first + point + 1, first + point + 2];
    return spin === 'ccw' ? [first, c, b] : [first, b, c];
  }).flat();
}

function rootOf(stations: readonly BladeStation[]): readonly BladeStation[] {
  const [first] = stations;
  if (first === undefined) {
    return [];
  }
  const chordRatio = Math.min(first.chordRatio, HUB.radius);
  return [{ ...first, radiusRatio: ROOT_RATIO, chordRatio }];
}

/** One blade, to the right. */
function blade({ stations, section, radiusM }: PropellerShape, spin: Spin): BufferGeometry {
  const rings = [...rootOf(stations), ...stations];
  const ring = section.length;
  const points = rings.flatMap((station) =>
    section.flatMap((point) => bladePoint(station, point, radiusM, spin)),
  );
  const facets = Array.from({ length: rings.length - 1 }, (_, row) =>
    Array.from({ length: ring - 1 }, (__, column) => facet(row * ring + column, ring, spin)).flat(),
  ).flat();
  const uv = rings.flatMap(({ radiusRatio, chordRatio }) =>
    section.flatMap(([aft]) => [radiusRatio * radiusM, aft * chordRatio * radiusM]),
  );
  const geometry = new BufferGeometry();
  geometry.setAttribute('position', new Float32BufferAttribute(points, 3));
  geometry.setAttribute('uv', new Float32BufferAttribute(uv, 2));
  geometry.setIndex([...facets, ...tip((rings.length - 1) * ring, ring, spin)]);
  geometry.computeVertexNormals();
  return geometry;
}

/** A propeller that turns `spin`: its blades, evenly around its hub. */
export function propellerGeometry(propeller: PropellerShape, spin: Spin): BufferGeometry {
  const { radiusM, blades } = propeller;
  const first = blade(propeller, spin);
  const turned = Array.from({ length: blades }, (_, index) =>
    first.clone().rotateY((2 * Math.PI * index) / blades),
  );
  const hubRadiusM = HUB.radius * radiusM;
  return mergeGeometries([
    new CylinderGeometry(hubRadiusM, hubRadiusM, HUB.height * radiusM, HUB_SEGMENTS),
    ...turned,
  ]);
}
