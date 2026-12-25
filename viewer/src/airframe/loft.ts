/**
 * Surfaces drawn through cross-sections: wings and fuselages (#52).
 *
 * Places are in body axes; the geometry is on the screen's. Texture coordinates are in meters.
 */
import { BufferGeometry, Float32BufferAttribute, ShapeUtils, Vector2 } from 'three/webgpu';

import { toRenderPosition } from '../frames.ts';
import type { NedVector } from '../frames.ts';

/** A place in meters on a part, for the patterns of its material. */
export type Texture = readonly [u: number, v: number];

/** A corner of a surface. */
export interface Corner {
  readonly place: NedVector;
  readonly texture: Texture;
}

/** The surface whose triangles `index` lists, three of the `corners` at a time. */
export function surface(corners: readonly Corner[], index: readonly number[]): BufferGeometry {
  const geometry = new BufferGeometry();
  const places = corners.flatMap(({ place }) => toRenderPosition(place));
  const textures = corners.flatMap(({ texture }) => texture);
  geometry.setAttribute('position', new Float32BufferAttribute(places, 3));
  geometry.setAttribute('uv', new Float32BufferAttribute(textures, 2));
  geometry.setIndex([...index]);
  geometry.computeVertexNormals();
  return geometry;
}

/** The two triangles between points `a` and `a + 1` of one ring and the next. */
function facet(a: number, ring: number, turned: boolean): readonly number[] {
  const [b, c, d] = [a + 1, a + ring, a + ring + 1];
  return turned ? [a, c, b, b, c, d] : [a, b, c, b, d, c];
}

/**
 * The skin over `rings`, each with the same number of points. It faces outward if the rings run
 * counterclockwise seen from the last of them; if they run clockwise, `turned` faces it outward.
 */
export function skin(rings: readonly (readonly Corner[])[], turned: boolean): BufferGeometry {
  const ring = rings[0]?.length ?? 0;
  const index = rings
    .slice(1)
    .flatMap((_, row) =>
      Array.from({ length: Math.max(ring - 1, 0) }, (__, point) =>
        facet(row * ring + point, ring, turned),
      ).flat(),
    );
  return surface(rings.flat(), index);
}

/** The triangles that fill the closed `outline`, each running counterclockwise. */
export function filling(outline: readonly Texture[]): readonly number[] {
  const flat = outline.map(([x, y]) => new Vector2(x, y));
  return ShapeUtils.triangulateShape([...flat], []).flatMap(([a = 0, b = 0, c = 0]) => {
    const [first, second, third] = [flat[a], flat[b], flat[c]];
    if (first === undefined || second === undefined || third === undefined) {
      return [];
    }
    const twiceTheArea = second.clone().sub(first).cross(third.clone().sub(first));
    return twiceTheArea < 0 ? [a, c, b] : [a, b, c];
  });
}
