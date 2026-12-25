/** A fuselage, pod or boom: a skin through its elliptical cross-sections (#52). */
import type { BufferGeometry } from 'three/webgpu';
import { mergeGeometries } from 'three/addons/utils/BufferGeometryUtils.js';

import type { NedVector } from '../frames.ts';
import { filling, skin, surface } from './loft.ts';
import type { Corner } from './loft.ts';
import type { CrossSection } from './shape.ts';

const SEGMENTS = 32;

/** Points around the section, from its underside up the right side, over the top and back. */
function around({ center, widthM, heightM }: CrossSection): readonly NedVector[] {
  return Array.from({ length: SEGMENTS + 1 }, (_, point) => {
    const angle = (2 * Math.PI * point) / SEGMENTS;
    return [
      center[0],
      center[1] + (widthM / 2) * Math.sin(angle),
      center[2] + (heightM / 2) * Math.cos(angle),
    ];
  });
}

/**
 * Has the first and the last point around each section share one normal. They are one place, on the
 * section's plane of symmetry, so nothing of the normal points to a side.
 */
function joined(geometry: BufferGeometry): BufferGeometry {
  const normal = geometry.getAttribute('normal');
  for (let first = 0; first < normal.count; first += SEGMENTS + 1) {
    const last = first + SEGMENTS;
    for (const place of [first, last]) {
      normal.setX(place, 0);
    }
  }
  geometry.normalizeNormals();
  return geometry;
}

/** The skin through `sections`, nose to tail. */
function tube(sections: readonly CrossSection[]): BufferGeometry {
  const rings = sections.map((section): readonly Corner[] => {
    const roundM = (Math.PI * (section.widthM + section.heightM)) / 2;
    return around(section).map((place, point) => ({
      place,
      texture: [(roundM * point) / SEGMENTS, place[0]],
    }));
  });
  return joined(skin(rings, false));
}

/** The flat end at `section`, facing forward or `aft`. */
function flatEnd(section: CrossSection, aft: boolean): BufferGeometry {
  const corners = around(section).map((place): Corner => ({
    place,
    texture: [place[1], place[2]],
  }));
  // From right to down is counterclockwise about the forward axis.
  const index = filling(corners.map(({ texture }) => texture));
  return surface(corners, aft ? index.toReversed() : index);
}

/** A fuselage through `sections`, nose to tail. */
export function fuselageGeometry(sections: readonly CrossSection[]): BufferGeometry {
  const [nose, tail] = [sections[0], sections.at(-1)];
  return mergeGeometries([
    tube(sections),
    ...(nose === undefined ? [] : [flatEnd(nose, false)]),
    ...(tail === undefined ? [] : [flatEnd(tail, true)]),
  ]);
}
