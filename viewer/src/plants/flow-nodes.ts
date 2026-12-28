/** The air near the ground as the graphics card works it out at each plant (#63). As `airAt`, and uneven. */
import { clamp, cos, dot, float, length, max, pow, select, uniform, vec2 } from 'three/tsl';
import { Vector2, Vector4 } from 'three/webgpu';
import type { Node } from 'three/webgpu';

import { WALL_JET } from '../downwash/wash.ts';
import type { MapVector } from '../downwash/wash.ts';
import { unevenAt } from '../ground/sampling.ts';
import type { PhotoNodes } from '../ground/sampling.ts';
import { MOST_GUSTS } from './flow.ts';
import type { Flow } from './flow.ts';

type Float = Node<'float'>;
type Vec2 = Node<'vec2'>;

/**
 * How uneven the wind is near the ground: the standard deviation of its speed over its speed. Over open
 * grass it is 2.5 times the friction velocity, and the wind 2 m up is 10.5 times that.
 */
const UNEVEN = 0.24;
/** The patches of it, in meters, and the part that each has. */
const PATCHES = [
  { sizeM: 6, part: 0.8 },
  { sizeM: 1.5, part: 0.6 },
] as const;
/** The same for the wash of rotors, whose blades pass one after another. */
const WASH_UNEVEN = { sizeM: 0.25, part: 0.5, speedMS: 3 } as const;
/** The standard deviation of the patches as they come. */
const SPREAD = 0.25;

/** East and north, the order in which the graphics card has places. */
function set(vector: Vector2, [north, east]: MapVector): void {
  vector.set(east, north);
}

/** A gust: its peak to the east and to the north; and the air crossed, its length, and where it ends in lengths. */
function gustUniforms(): { readonly peak: Vector2; readonly passing: Vector4 } {
  return { peak: new Vector2(), passing: new Vector4(0, 1, 1, 0) };
}

export class FlowNodes {
  readonly #photos: PhotoNodes;
  readonly #time = uniform(0);
  readonly #steady = uniform(new Vector2());
  readonly #along = uniform(new Vector2(0, 1));
  readonly #at = uniform(new Vector2());
  readonly #washAt = uniform(new Vector2());
  /** Where the wash is fastest, and how fast. */
  readonly #wash = uniform(new Vector2(1, 0));
  readonly #gusts = Array.from({ length: MOST_GUSTS }, () => {
    const { peak, passing } = gustUniforms();
    return { peak: uniform(peak), passing: uniform(passing) };
  });

  readonly #unevenness: number;

  /** `unevenness` is 1 for air as uneven as it is outdoors, and 0 for that of `airAt`. */
  constructor(photos: PhotoNodes, unevenness = 1) {
    this.#photos = photos;
    this.#unevenness = unevenness;
  }

  /** Has the air be that of `flow` from the next picture on. */
  show({ timeS, steadyMS, along, at, wash, gusts }: Flow): void {
    this.#time.value = timeS;
    set(this.#steady.value, steadyMS);
    set(this.#along.value, along);
    set(this.#at.value, at);
    set(this.#washAt.value, wash.at);
    this.#wash.value.set(wash.peakM, wash.peakMS);
    this.#gusts.forEach(({ peak, passing }, index) => {
      const gust = gusts[index];
      set(peak.value, gust?.peakMS ?? [0, 0]);
      const { crossedM = 0, lengthM = 1, falls = false } = gust ?? {};
      passing.value.set(crossedM, lengthM, falls ? 2 : 1, 0);
    });
  }

  /** The time in the flight, in seconds. */
  get time(): Float {
    return this.#time;
  }

  /** The air at a place, to the east and to the north, in m/s. */
  at(place: Vec2): Vec2 {
    const steady = vec2(this.#steady);
    const carried = place.sub(steady.mul(this.#time));
    const gusting = this.#gusting(place);
    const wind = steady.add(gusting);
    const ripple = PATCHES.reduce<Float>(
      (sum, { sizeM, part }) => sum.add(unevenAt(this.#photos, sizeM, carried).mul(part)),
      float(0),
    );
    const uneven = ripple.mul((this.#unevenness * UNEVEN) / SPREAD).add(1);
    return wind.mul(max(uneven, 0)).add(this.#washing(place));
  }

  /** What the gusts add. */
  #gusting(place: Vec2): Vec2 {
    const beyond = dot(place.sub(this.#at), vec2(this.#along));
    return this.#gusts.reduce<Vec2>(
      (sum, { peak, passing }) => {
        const lengths = clamp(passing.x.sub(beyond).div(passing.y), 0, passing.z);
        const share = cos(lengths.mul(Math.PI)).oneMinus().div(2);
        return sum.add(vec2(peak).mul(share));
      },
      vec2(0, 0),
    );
  }

  /** What the rotors add. */
  #washing(place: Vec2): Vec2 {
    const from = place.sub(this.#washAt);
    const away = max(length(from), 1e-3);
    const share = away.div(this.#wash.x);
    const falling = pow(max(share, 1), -WALL_JET.power);
    const speed = this.#wash.y.mul(select(share.lessThan(1), share, falling));
    const { sizeM, part, speedMS } = WASH_UNEVEN;
    const outward = from.div(away);
    const moving = place.sub(outward.mul(this.#time.mul(speedMS)));
    const strength = (this.#unevenness * part) / SPREAD / 2;
    const uneven = unevenAt(this.#photos, sizeM, moving).mul(strength);
    return outward.mul(speed).mul(max(uneven.add(1), 0));
  }
}
