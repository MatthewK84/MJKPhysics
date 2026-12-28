/** What a plant's trunk and leaves look like close by, from the picture of leaves (#63). */
import { attribute, float, mix, texture, uv, vec3 } from 'three/tsl';
import type { Color, DataTexture, Node } from 'three/webgpu';

type Float = Node<'float'>;
type Vec3 = Node<'vec3'>;

/** The mean colors of the plants. */
export interface PlantColors {
  readonly pine: Color;
  readonly shrub: Color;
  readonly bark: Color;
}

/** How much of a point has to be covered for it to be drawn. */
const COVERED = 0.4;

/** A plant's surface at each point. */
export interface Foliage {
  readonly color: Vec3;
  readonly isThere: Node<'bool'>;
}

/** Shades of a leaf from the darkest in the picture to the lightest. */
function shaded({ r, g, b }: Color, light: Float): Vec3 {
  return vec3(r, g, b).mul(light.mul(0.9).add(0.45));
}

/** The surface of a plant with `leaves` of this color, darker where less of the sky is seen. */
export function foliage(sprays: DataTexture, leaves: Color, bark: Color): Foliage {
  const seen = texture(sprays, uv()).toVar();
  const open = attribute<'vec3'>('leaf', 'vec3').z;
  const color = mix(shaded(leaves, seen.x), shaded(bark, float(0.6)), seen.y);
  return { color: color.mul(open), isThere: seen.w.greaterThan(COVERED) };
}
