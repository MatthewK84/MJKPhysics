/** What the ground looks like at each place: its materials, laid over one another. */
import { clamp, float, floor, hash, max, mix, smoothstep, vec3 } from 'three/tsl';
import type { Color, Node } from 'three/webgpu';

import { apron, besidePaved, east, joints, north, paint, runway } from './marks.ts';
import { either, only, sampled, uneven } from './sampling.ts';
import type { Choice, PhotoNodes } from './sampling.ts';

type Float = Node<'float'>;
type Vec2 = Node<'vec2'>;
type Vec3 = Node<'vec3'>;

/** The mean colors of the ground's surfaces in full light. */
export interface GroundColors {
  readonly grass: Color;
  readonly soil: Color;
  readonly concrete: Color;
  readonly asphalt: Color;
  readonly paint: Color;
}

/** How the ground is at a place. */
export interface GroundSurface {
  readonly color: Vec3;
  /** Which way it faces: how far toward the east and the north for 1 up. */
  readonly slope: Vec2;
  readonly roughness: Float;
}

/** Patches of a size, as `uneven` gives them. */
type Patchy = (sizeM: number) => Float;

/** Uneven brightness around 1, in patches of about `sizeM`, fading out where they get tiny. */
function patches(patchy: Patchy, sizeM: number, strength: number): Float {
  return patchy(sizeM).mul(strength).add(1);
}

/** Where the grass is worn down to the soil: in patches, and beside what is paved. */
function bare(patchy: Patchy): Float {
  const ragged = patchy(0.35).mul(0.5).add(patchy(1.7).mul(0.5));
  const beside = smoothstep(0.55, 0.05, besidePaved().add(ragged.mul(0.4)));
  const worn = smoothstep(0.42, 0.62, patchy(9).add(ragged.mul(0.35)));
  return max(beside, worn.mul(0.85));
}

/** Concrete slabs, each a little lighter or darker than the next, darker at their joints. */
function slabs(patchy: Patchy): Float {
  const slab = hash(floor(north).add(64).mul(128).add(floor(east)).add(64));
  return slab
    .mul(0.12)
    .add(0.94)
    .mul(patches(patchy, 0.9, 0.06))
    .mul(joints().mul(-0.6).add(1));
}

/** The mean color at each place. Its edges are exact shares, so they are smooth from afar. */
function meanColor(
  { grass, soil, concrete, asphalt }: GroundColors,
  worn: Float,
  patchy: Patchy,
): Vec3 {
  const light = ({ r, g, b }: Color, by: Float): Vec3 => vec3(r, g, b).mul(by);
  const land = mix(
    light(grass, patches(patchy, 1.3, 0.12).mul(patches(patchy, 23, 0.2))),
    light(soil, patches(patchy, 3, 0.1)),
    worn,
  );
  const beside = mix(land, light(concrete, slabs(patchy)), apron());
  return mix(beside, light(asphalt, patches(patchy, 6, 0.12)), runway());
}

/** The one material whose pattern shows at each place. */
function patternAt(worn: Float): Choice {
  const land = either(worn.greaterThan(0.5), only('soil'), only('grass'));
  const beside = either(apron().greaterThan(0.5), only('concrete'), land);
  return either(runway().greaterThan(0.5), only('asphalt'), beside);
}

/** The ground at each place. With `isVaried` its photos' repeats are hidden. */
export function groundSurface(
  colors: GroundColors,
  photos: PhotoNodes,
  isVaried: boolean,
): GroundSurface {
  const patchy: Patchy = (sizeM) => uneven(photos, sizeM);
  const worn = bare(patchy);
  const { pattern, slope, roughness } = sampled(photos, patternAt(worn), isVaried);
  // Paint is worn thin in places.
  const faded = clamp(patchy(0.12).mul(0.5).add(patchy(0.6).mul(0.4)).add(1.02), 0.55, 1);
  const painted = paint().mul(faded);
  const { r, g, b } = colors.paint;
  return {
    color: mix(meanColor(colors, worn, patchy).mul(pattern), vec3(r, g, b), painted),
    slope: slope.mul(painted.mul(-0.4).add(1)),
    roughness: mix(roughness, float(0.6), painted),
  };
}

/** The direction, of length 1, that a surface with this `slope` faces: east, north and up. */
export function facing(slope: Vec2): Vec3 {
  return vec3(slope, 1).normalize();
}
