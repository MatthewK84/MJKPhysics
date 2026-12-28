/**
 * Light that lands beside its place, because something moved or is out of focus (#66).
 *
 * Every point of the scene spreads its light over a stretch or a disk of the picture. A point of the picture
 * therefore looks around for what spreads as far as here. What is nearer covers it by its own spread. What is
 * farther is seen only as far as the point itself lets light past, which is by the point's spread. Whatever no
 * neighbor covers keeps the point's own light, so light is neither made nor lost.
 */
import {
  Fn,
  If,
  Loop,
  clamp,
  float,
  int,
  ivec2,
  max,
  min,
  mix,
  perspectiveDepthToViewZ,
  rtt,
  screenCoordinate,
  screenSize,
  uniform,
  uniformArray,
  uv,
  vec2,
  vec4,
} from 'three/tsl';
import { NearestFilter, Vector2 } from 'three/webgpu';
import type { Node, TextureNode, UniformArrayNode } from 'three/webgpu';

import { evenNoise } from './noise.ts';
import type { Taken } from './taken.ts';

type RTTNodeOptions = Parameters<typeof rtt>[3];

type Float = Node<'float'>;
type Vec2 = Node<'vec2'>;
type Vec4 = Node<'vec4'>;

/** Things closer in depth than this share of their distance count half as nearer, half as farther. */
const SAME_DEPTH = 0.02;
/** The farthest that motion spreads a point to each side, as a share of the picture's height. */
const LONGEST = 0.04;
/** The largest radius of a point out of focus, as a share of the picture's height. */
const WIDEST = 0.022;
/** The picture is cut into squares this many points wide to find where motion comes from. */
const TILE = 24;
/** Places looked at along each side of a square and its neighbors. */
const LOOKS = 9;
/** Each point of a sunflower's disk is this much farther around than the one before, in radians. */
const GOLDEN_ANGLE = 2.399963;

/** The scene that is spread: its light, how far away it is, and how far it moved since the last picture. */
export interface Seen {
  readonly light: TextureNode;
  readonly depth: TextureNode;
  readonly moved: TextureNode;
  readonly near: Float;
  readonly far: Float;
  /** Points of the picture for each of the canvas's. */
  readonly pointRatio: number;
}

/** `picture` at the place `at`, from 0 to 1. Unlike a plain lookup it may stand in a loop or a condition. */
function lookUp(picture: TextureNode, at: Vec2): TextureNode {
  // three.js's own `level` forgets the place of a picture that a pass drew.
  return Object.assign(picture.sample(at), { levelNode: int(0) });
}

/** Of the point `at`, counted from the picture's upper left. */
function within(at: Vec2): Node<'ivec2'> {
  return ivec2(clamp(at, vec2(0), screenSize.sub(1)));
}

/** How far away the point `at` is along the line of sight, in meters. */
function awayM({ depth, near, far }: Seen, at: Vec2): Float {
  return perspectiveDepthToViewZ(depth.load(within(at)).r, near, far).negate();
}

/** How far another place spreads into this one: by its own `theirs` if it is nearer, else by `ours`. */
function reach(hereM: Float, thereM: Float, ours: Float, theirs: Float): Float {
  const nearer = clamp(hereM.sub(thereM).div(hereM.mul(SAME_DEPTH)).add(0.5), 0, 1);
  return mix(ours, theirs, nearer);
}

/** `light` of this place, where `sum` holds others' light and, in its last number, how much they cover. */
function covered(light: Vec4, sum: Vec4): Vec4 {
  const over = max(sum.a, 1);
  return vec4(sum.rgb.div(over).add(light.rgb.mul(max(sum.a.oneMinus(), 0))), 1);
}

/** What can be looked up. */
interface Picture {
  readonly sample: (at: Vec2) => TextureNode;
}

function asDrawn(picture: Picture): TextureNode {
  return picture.sample(uv());
}

/** `node` drawn into a picture of its own. The times of its drawing are listed under `name`. */
export function pictureOf(node: Node, name: string, options: RTTNodeOptions): TextureNode {
  const picture = rtt(node, null, null, options);
  picture.name = name;
  return asDrawn(picture);
}

/** Smears what moves by as far as it goes while the shutter is open. */
export class Motion {
  readonly #share = uniform(0);

  set(taken: Taken): void {
    this.#share.value = taken.motionShare;
  }

  /** `seen` with motion blur from `samples` samples. */
  spread(seen: Seen, samples: number): TextureNode {
    const longest = this.#longestAround(seen);
    const smeared = Fn(() => {
      const here = screenCoordinate.xy;
      const light = lookUp(seen.light, uv()).toVar();
      const most = lookUp(longest, uv()).xy.mul(screenSize.y).toVar();
      const length = most.length().toVar();
      const answer = vec4(light.rgb, 1).toVar();
      If(length.greaterThan(0.5), () => {
        answer.assign(covered(light, this.#along(seen, here, most, length, samples)));
      });
      return answer;
    });
    return pictureOf(smeared(), 'MotionBlur', { resolutionScale: seen.pointRatio });
  }

  /** How far the point `at` moves to each side of its place while the shutter is open, in points. */
  #halfWay({ moved }: Seen, at: Vec2): Vec2 {
    const whole = moved.load(within(at)).xy.mul(vec2(0.5, -0.5)).mul(screenSize);
    const half = whole.mul(this.#share).mul(0.5);
    const longest = screenSize.y.mul(LONGEST);
    return half.mul(min(longest.div(max(half.length(), 1e-4)), 1));
  }

  /** The longest way that anything goes in each square of the picture or beside it, in picture heights. */
  #longestAround(seen: Seen): TextureNode {
    const { pointRatio, moved } = seen;
    const share = this.#share;
    const search = Fn(() => {
      const longest = vec2(0).toVar();
      // A square is a point of this picture, whose own shape is the shape of the whole.
      const shape = vec2(screenSize.x.div(screenSize.y), 1);
      Loop(LOOKS * LOOKS, ({ i }) => {
        const [column, row] = [float(i.mod(LOOKS)), float(i.div(LOOKS))];
        const step = vec2(column, row)
          .div(LOOKS - 1)
          .sub(0.5)
          .mul(3);
        const at = uv().add(step.div(screenSize));
        const half = lookUp(moved, at).xy.mul(vec2(0.25, -0.25)).mul(shape).mul(share);
        If(half.length().greaterThan(longest.length()), () => {
          longest.assign(half);
        });
      });
      const limit = float(LONGEST).div(max(longest.length(), 1e-6));
      return vec4(longest.mul(min(limit, 1)), 0, 1);
    });
    return pictureOf(search(), 'MotionSquares', {
      minFilter: NearestFilter,
      magFilter: NearestFilter,
      resolutionScale: pointRatio / TILE,
    });
  }

  /** The light that others spread to `here` along `most`, and how much of it they cover. */
  #along(seen: Seen, here: Vec2, most: Vec2, length: Float, samples: number): Vec4 {
    const sum = vec4(0).toVar();
    const toward = most.div(length).toVar();
    const apart = length.mul(2 / samples).toVar();
    const hereM = awayM(seen, here).toVar();
    const ours = this.#halfWay(seen, here).dot(toward).abs().toVar();
    const shift = evenNoise(here).toVar();
    Loop(samples, ({ i }) => {
      const way = float(i).add(shift).mul(apart).sub(length).toVar();
      const there = here.add(toward.mul(way)).toVar();
      const theirs = this.#halfWay(seen, there).dot(toward).abs();
      const spread = reach(hereM, awayM(seen, there), ours, theirs).toVar();
      const isHere = clamp(spread.sub(way.abs()).div(apart).add(0.5), 0, 1);
      const share = apart
        .div(max(spread.mul(2), apart))
        .mul(isHere)
        .mul(clamp(spread, 0, 1));
      const light = lookUp(seen.light, there.div(screenSize));
      sum.addAssign(vec4(light.rgb.mul(share), share));
    });
    return sum;
  }
}

/** `count` places evenly spread over a disk of radius 1, as a sunflower's seeds are. */
function sunflower(count: number): Vector2[] {
  return Array.from({ length: count }, (_, seed) => {
    const [out, around] = [Math.sqrt((seed + 0.5) / count), seed * GOLDEN_ANGLE];
    return new Vector2(out * Math.cos(around), out * Math.sin(around));
  });
}

/** Makes a disk of every point that is nearer or farther than what the lens is focused on. */
export class Focus {
  readonly #focusM = uniform(1);
  readonly #farBlur = uniform(0);

  set({ focusM, farBlur }: Taken): void {
    this.#focusM.value = focusM;
    this.#farBlur.value = farBlur;
  }

  /** `seen` out of focus where it is, from `samples` samples. */
  spread(seen: Seen, samples: number): TextureNode {
    const places = uniformArray<'vec2'>(sunflower(samples), 'vec2');
    const blurred = Fn(() => {
      const light = lookUp(seen.light, uv()).toVar();
      const widest = this.#widest().toVar();
      const answer = vec4(light.rgb, 1).toVar();
      If(widest.greaterThan(0.5), () => {
        answer.assign(covered(light, this.#around(seen, places, widest, samples)));
      });
      return answer;
    });
    return pictureOf(blurred(), 'LensFocus', { resolutionScale: seen.pointRatio });
  }

  /** The radius of the disk that a point infinitely far away becomes, in points. */
  #farRadius(): Float {
    return this.#farBlur.mul(screenSize.y).mul(0.5);
  }

  /** The largest radius that is drawn. What is near the lens can be twice as far out as what is far away. */
  #widest(): Float {
    return min(this.#farRadius().mul(2), screenSize.y.mul(WIDEST));
  }

  /** The radius of the disk that a point `farM` away becomes, in points: Eq. (PIC-3). */
  #radius(farM: Float, widest: Float): Float {
    return min(farM.sub(this.#focusM).abs().div(farM).mul(this.#farRadius()), widest);
  }

  /** The light that others spread to this point, and how much of it they cover. */
  #around(seen: Seen, places: UniformArrayNode<'vec2'>, widest: Float, samples: number): Vec4 {
    const here = screenCoordinate.xy;
    const sum = vec4(0).toVar();
    const hereM = awayM(seen, here).toVar();
    const ours = this.#radius(hereM, widest).toVar();
    // Each sample stands for a part of the disk that is this wide.
    const apart = widest.div(Math.sqrt(samples)).toVar();
    Loop(samples, ({ i }) => {
      const way = places.element(i).mul(widest).toVar();
      const there = here.add(way).toVar();
      const thereM = awayM(seen, there).toVar();
      const spread = reach(hereM, thereM, ours, this.#radius(thereM, widest)).toVar();
      const isHere = clamp(spread.sub(way.length()).add(0.5), 0, 1);
      const part = apart.div(max(spread, apart));
      const share = part
        .mul(part)
        .mul(isHere)
        .mul(clamp(spread, 0, 1));
      const light = lookUp(seen.light, there.div(screenSize));
      sum.addAssign(vec4(light.rgb.mul(share), share));
    });
    return sum;
  }
}
