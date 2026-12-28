/** What the ground looks like at each place: its materials, laid over one another. */
import { clamp, float, floor, hash, length, max, mix, smoothstep, vec3 } from 'three/tsl';
import type { Color, Node } from 'three/webgpu';

import {
  POND,
  apron,
  besidePaved,
  besidePond,
  east,
  joints,
  north,
  paint,
  runway,
} from './marks.ts';
import { either, only, sampled, uneven } from './sampling.ts';
import type { Choice, PhotoNodes } from './sampling.ts';

type Float = Node<'float'>;
type Vec2 = Node<'vec2'>;
type Vec3 = Node<'vec3'>;

/** The mean colors of the ground's surfaces in full light. */
export interface GroundColors {
  readonly grass: Color;
  readonly soil: Color;
  readonly forest: Color;
  readonly rock: Color;
  readonly concrete: Color;
  readonly asphalt: Color;
  readonly paint: Color;
}

/** The lay of the land at each place. */
export interface GroundLay {
  /** How steeply it rises to the east and to the north. */
  readonly rise: Vec2;
  /** 1 where there are an apron and a runway, 0 on a land without them. */
  readonly paving: Float;
  /** The place, east and north of the start. */
  readonly place: Vec2;
}

/** How the ground is at a place. */
export interface GroundSurface {
  readonly color: Vec3;
  /** Which way it faces: how far toward the east and the north for 1 up. */
  readonly slope: Vec2;
  readonly roughness: Float;
}

/** Patches of a size, as `uneven` gives them. */
export type Patchy = (sizeM: number) => Float;

/** Uneven brightness around 1, in patches of about `sizeM`, fading out where they get tiny. */
function patches(patchy: Patchy, sizeM: number, strength: number): Float {
  return patchy(sizeM).mul(strength).add(1);
}

/** What covers the land at a place: grass, but for these shares. */
export interface Cover {
  readonly soil: Float;
  readonly forest: Float;
  readonly rock: Float;
  readonly water: Float;
}

/** Still water: it reflects the sky, and shows a little of the mud under it. */
const WATER = { shown: 0.12, roughness: 0.06, shoreM: 0.8 } as const;
/** From a rise of the first on there is rock among the grass, and from the second nothing else. */
const ROCKY = { some: 0.7, all: 1.05 } as const;
/** Trees grow on hillsides, not on the plain. */
const WOODED = { some: 0.1, all: 0.3 } as const;

/** What covers the land: rock where it is steep, and woods on the hills. */
export function coverOf(patchy: Patchy, { rise, paving, place }: GroundLay): Cover {
  const steep = length(rise);
  const ragged = patchy(7).mul(0.5).add(patchy(31).mul(0.4));
  const hilly = smoothstep(WOODED.some, WOODED.all, steep.add(patchy(240).mul(0.1)));
  const dense = smoothstep(-0.25, 0.15, patchy(17).mul(0.6).add(patchy(110)));
  const beyondShore = besidePond(place).add(patchy(2.5).mul(POND.unevenM)).toVar();
  const muddy = smoothstep(WATER.shoreM, 0, beyondShore).mul(paving);
  return {
    water: smoothstep(0.03, -0.03, beyondShore).mul(paving),
    soil: max(bare(patchy, paving, place), muddy),
    forest: hilly.mul(dense),
    rock: smoothstep(ROCKY.some, ROCKY.all, steep.add(ragged.mul(0.35))),
  };
}

/** Where the grass is worn down to the soil: in patches, and beside what is paved. */
function bare(patchy: Patchy, paving: Float, place: Vec2): Float {
  const ragged = patchy(0.35).mul(0.5).add(patchy(1.7).mul(0.5));
  const beside = smoothstep(0.55, 0.05, besidePaved(place).add(ragged.mul(0.4))).mul(paving);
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

/** The mean color of the grass at each place. */
export function grassColor({ r, g, b }: Color, patchy: Patchy): Vec3 {
  return vec3(r, g, b).mul(patches(patchy, 1.3, 0.12).mul(patches(patchy, 23, 0.2)));
}

/** The mean color at each place. Its edges are exact shares, so they are smooth from afar. */
function meanColor(
  { grass, soil, forest, rock, concrete, asphalt }: GroundColors,
  cover: Cover,
  patchy: Patchy,
  paving: Float,
): Vec3 {
  const light = ({ r, g, b }: Color, by: Float): Vec3 => vec3(r, g, b).mul(by);
  const open = mix(grassColor(grass, patchy), light(soil, patches(patchy, 3, 0.1)), cover.soil);
  const wooded = mix(open, light(forest, patches(patchy, 5, 0.4)), cover.forest);
  const land = mix(wooded, light(rock, patches(patchy, 40, 0.25)), cover.rock);
  const beside = mix(land, light(concrete, slabs(patchy)), apron().mul(paving));
  return mix(beside, light(asphalt, patches(patchy, 6, 0.12)), runway().mul(paving));
}

/** The one material whose pattern shows at each place. */
function patternAt({ soil, rock }: Cover, paving: Float): Choice {
  const open = either(soil.greaterThan(0.5), only('soil'), only('grass'));
  const land = either(rock.greaterThan(0.5), only('rock'), open);
  const beside = either(apron().mul(paving).greaterThan(0.5), only('concrete'), land);
  return either(runway().mul(paving).greaterThan(0.5), only('asphalt'), beside);
}

/** The ground at each place. With `isVaried` its photos' repeats are hidden. */
export function groundSurface(
  colors: GroundColors,
  photos: PhotoNodes,
  isVaried: boolean,
  lay: GroundLay,
): GroundSurface {
  const patchy: Patchy = (sizeM) => uneven(photos, sizeM);
  const { rise, paving } = lay;
  const cover = coverOf(patchy, lay);
  const { pattern, slope, roughness } = sampled(photos, patternAt(cover, paving), isVaried);
  // Paint is worn thin in places.
  const faded = clamp(patchy(0.12).mul(0.5).add(patchy(0.6).mul(0.4)).add(1.02), 0.55, 1);
  const painted = paint().mul(faded).mul(paving);
  const { r, g, b } = colors.paint;
  const dry = mix(meanColor(colors, cover, patchy, paving).mul(pattern), vec3(r, g, b), painted);
  const { water } = cover;
  return {
    color: dry.mul(mix(float(1), WATER.shown, water)),
    slope: slope.mul(painted.mul(-0.4).add(1)).mul(water.oneMinus()).sub(rise),
    roughness: mix(mix(roughness, float(0.6), painted), float(WATER.roughness), water),
  };
}

/** The direction, of length 1 on the screen's axes, that a surface with this `slope` faces. */
export function facing(slope: Vec2): Vec3 {
  return vec3(slope.x, 1, slope.y.negate()).normalize();
}
