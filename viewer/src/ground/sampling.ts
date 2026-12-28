/**
 * Reading the ground's photos without showing that they repeat, and no more of them than a place needs.
 *
 * Each place takes a copy of the photo, moved by an amount that is the same all over its region. Between
 * two regions it goes over from one copy to the other, sooner where they are alike. The idea is Inigo
 * Quilez's "texture repetition", technique 3. The photos are moved and not turned, so which way the surface
 * faces stays right.
 */
import {
  Fn,
  If,
  clamp,
  dFdx,
  dFdy,
  float,
  floor,
  fract,
  int,
  mix,
  select,
  sin,
  smoothstep,
  texture,
  vec2,
  vec3,
} from 'three/tsl';
import type { Node, TextureNode } from 'three/webgpu';

import { MATERIALS, layerIndex } from './materials.ts';
import type { GroundMaterial, Layer } from './materials.ts';
import { east, north } from './marks.ts';
import { PATCHES, patchPicture } from './noise.ts';
import type { GroundPhotos } from './photos.ts';

type Float = Node<'float'>;
type Int = Node<'int'>;
type Vec2 = Node<'vec2'>;
type Vec3 = Node<'vec3'>;
type Vec4 = Node<'vec4'>;

/** The photos as the graphics card reads them. They can be replaced while the page runs. */
export interface PhotoNodes {
  readonly colors: TextureNode;
  readonly details: TextureNode;
  /** Patches that no two places near each other have alike. */
  readonly patches: TextureNode;
}

/** What one material looks like at a place. */
export interface Sampled {
  /** The color over the photo's mean color, so 1 on average. */
  readonly pattern: Vec3;
  /** Which way the surface faces, over its own up: how far toward the east and the north. */
  readonly slope: Vec2;
  readonly roughness: Float;
}

/** A material at a place: which of the photos, and what its numbers are. */
export interface Choice {
  readonly layer: Int;
  readonly sizeM: Float;
  readonly mean: Vec3;
  /** The roughness of black, and how much more white has. */
  readonly roughness: Vec2;
}

/** Copies of a photo to choose from, and how wide the region of each is, in photos. */
const COPIES = 8;
const REGION = 2.5;
/** The part of the way from one region to the next where both copies show. */
const BETWEEN = { from: 0.3, to: 0.7 } as const;
/** How much sooner a place goes over where the two copies are unlike. */
const SOONER = 1.2;

export function photoNodes({ colors, details }: GroundPhotos): PhotoNodes {
  return { colors: texture(colors), details: texture(details), patches: texture(patchPicture()) };
}

/**
 * Between -1 and 1, 0 on average, in patches of about `sizeM`. Seen from so far that they get tiny it is
 * 0, as in the smallest copies of the picture.
 */
export function uneven({ patches }: PhotoNodes, sizeM: number): Float {
  const place = vec2(east, north).div(sizeM * PATCHES);
  // Patches of another size begin elsewhere, so that no place has the middle of them all.
  const own = patches.sample(place.add(sizeM * 7.31));
  return own.x.mul(2).sub(1);
}

/** The same at any `place`, east and north of the start. It does not fade, so it is for what is near. */
export function unevenAt({ patches }: PhotoNodes, sizeM: number, place: Vec2): Float {
  const own = patches.sample(place.div(sizeM * PATCHES).add(sizeM * 7.31)).level(float(0));
  return own.x.mul(2).sub(1);
}

/** The choice of `layer` everywhere. */
export function only(layer: Layer): Choice {
  const { sizeM, mean, roughness }: GroundMaterial = MATERIALS[layer];
  const [black, white] = roughness;
  return {
    layer: int(layerIndex(layer)),
    sizeM: float(sizeM),
    mean: vec3(...mean),
    roughness: vec2(black, white - black),
  };
}

/** `one` where `isOne`, `other` elsewhere. */
export function either(isOne: Node<'bool'>, one: Choice, other: Choice): Choice {
  return {
    layer: select(isOne, one.layer, other.layer),
    sizeM: select(isOne, one.sizeM, other.sizeM),
    mean: select(isOne, one.mean, other.mean),
    roughness: select(isOne, one.roughness, other.roughness),
  };
}

/** Reads `photos`, for a choice at a place that is the same all over it. */
type Reader = (photos: TextureNode, copy: Float) => Vec4;

function readerOf(
  patches: TextureNode,
  { layer, sizeM }: Choice,
): { readonly read: Reader; readonly at: Float } {
  const ground = vec2(east, north);
  // How the place changes from point to point has to be known before any branch.
  const place = ground.div(sizeM).toVar();
  const across = dFdx(ground).div(sizeM).toVar();
  const up = dFdy(ground).div(sizeM).toVar();
  // The size changes where two materials meet, so here too the change from point to point is given.
  const wide = REGION * PATCHES;
  const region = patches.sample(place.div(wide)).grad(across.div(wide), up.div(wide));
  const at = region.x.mul(COPIES).toVar();
  const read: Reader = (picture, copy) =>
    picture
      .sample(place.add(sin(vec2(3, 7).mul(copy))))
      .depth(layer)
      .grad(across, up);
  return { read, at };
}

/** One photo of a choice, its repeats hidden if `isVaried`. */
function photo(photos: TextureNode, patches: TextureNode, choice: Choice, isVaried: boolean): Vec4 {
  const shown = Fn((): Vec4 => {
    const { read, at } = readerOf(patches, choice);
    if (!isVaried) {
      return read(photos, float(0));
    }
    const [copy, way] = [floor(at).toVar(), fract(at).toVar()];
    const nearest = select(way.lessThan(0.5), copy, copy.add(1));
    const result = read(photos, nearest).toVar();
    If(way.greaterThan(BETWEEN.from).and(way.lessThan(BETWEEN.to)), () => {
      const second = read(photos, copy.mul(2).add(1).sub(nearest)).toVar();
      const isFirst = way.lessThan(0.5);
      const [one, other] = [select(isFirst, result, second), select(isFirst, second, result)];
      const share = way.sub(BETWEEN.from).div(BETWEEN.to - BETWEEN.from);
      const unlike = one.rgb
        .sub(other.rgb)
        .dot(vec3(1, 1, 1))
        .mul(SOONER);
      const bent = share.sub(unlike.mul(share).mul(share.oneMinus()));
      result.assign(mix(one, other, smoothstep(0, 1, bent)));
    });
    return result;
  });
  return shown();
}

/** What `choice` looks like. */
export function sampled(photos: PhotoNodes, choice: Choice, isVaried: boolean): Sampled {
  const color = photo(photos.colors, photos.patches, choice, isVaried);
  const detail = photo(photos.details, photos.patches, choice, isVaried);
  const { x: black, y: more } = choice.roughness;
  return {
    pattern: color.rgb.div(choice.mean),
    slope: detail.rg.mul(2).sub(256 / 255),
    roughness: clamp(detail.b.mul(more).add(black), 0, 1),
  };
}
