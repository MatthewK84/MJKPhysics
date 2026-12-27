/**
 * What an airframe's small parts look like: molded plastic, bare metal, wires, chips and lights.
 *
 * Every corner carries its own color, roughness, metal and glow, so all the small parts of a vehicle
 * take one draw call however many materials they have.
 */
import { BufferAttribute, MeshStandardNodeMaterial } from 'three/webgpu';
import type { BufferGeometry, Color } from 'three/webgpu';
import { attribute } from 'three/tsl';

/** What a small part is made of. */
export interface Finish {
  readonly color: Color;
  readonly roughness: number;
  readonly metal: number;
  /** The brightness of a part that is a lamp, in thousands of cd/m². */
  readonly glow: number;
}

export function molded(color: Color, roughness = 0.5): Finish {
  return { color, roughness, metal: 0, glow: 0 };
}

export function metal(color: Color, roughness = 0.35): Finish {
  return { color, roughness, metal: 1, glow: 0 };
}

/** A small light that is on. */
export function lamp(color: Color, glow: number): Finish {
  return { color, roughness: 0.3, metal: 0, glow };
}

/** `count` corners with the same `numbers`. */
function each(count: number, numbers: readonly number[]): BufferAttribute {
  const all = Float32Array.from(
    { length: count * numbers.length },
    (_, at) => numbers[at % numbers.length] ?? 0,
  );
  return new BufferAttribute(all, numbers.length);
}

/** `geometry` with `finish` at each of its corners. */
export function finished(geometry: BufferGeometry, finish: Finish): BufferGeometry {
  const { count } = geometry.getAttribute('position');
  const { r, g, b } = finish.color;
  return geometry
    .setAttribute('finishColor', each(count, [r, g, b]))
    .setAttribute('finish', each(count, [finish.roughness, finish.metal, finish.glow]));
}

/** The material of every small part. */
export function fittingsMaterial(): MeshStandardNodeMaterial {
  const base = attribute<'vec3'>('finishColor', 'vec3');
  const finish = attribute<'vec3'>('finish', 'vec3');
  const material = new MeshStandardNodeMaterial();
  material.colorNode = base;
  material.roughnessNode = finish.x;
  material.metalnessNode = finish.y;
  material.emissiveNode = base.mul(finish.z);
  return material;
}
