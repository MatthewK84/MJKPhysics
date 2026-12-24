/**
 * A propeller's hub, and its blades, lofted through the stations that blade element theory flies (#36).
 *
 * The propeller lies around the screen's origin with its thrust upward and its first blade to the
 * right. Each station is the airfoil's outline at the station's chord, turned by its twist about
 * the quarter chord.
 */
import { BufferGeometry, CylinderGeometry, Float32BufferAttribute } from 'three/webgpu';
import { mergeGeometries } from 'three/addons/utils/BufferGeometryUtils.js';

import type { RenderVector } from '../frames.ts';
import { HUB, QUARTER_CHORD, bladeRings } from './coverage.ts';
import type { BladeStation, PropellerShape, SectionPoint, Spin } from './shape.ts';

const HUB_SEGMENTS = 24;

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

/** One blade, to the right. */
function blade(propeller: PropellerShape, spin: Spin): BufferGeometry {
  const { section, radiusM } = propeller;
  const rings = bladeRings(propeller);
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

/** The blades of a propeller that turns `spin`, evenly around its hub. */
export function bladesGeometry(propeller: PropellerShape, spin: Spin): BufferGeometry {
  const first = blade(propeller, spin);
  return mergeGeometries(
    Array.from({ length: propeller.blades }, (_, index) =>
      first.clone().rotateY((2 * Math.PI * index) / propeller.blades),
    ),
  );
}

/** A propeller's hub. */
export function hubGeometry({ radiusM }: PropellerShape): BufferGeometry {
  const hubRadiusM = HUB.radius * radiusM;
  return new CylinderGeometry(hubRadiusM, hubRadiusM, HUB.height * radiusM, HUB_SEGMENTS);
}
