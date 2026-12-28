/** Where a bent lens finds each point of its picture in a straight one, on the graphics card (#38). */
import type { Node } from 'three/webgpu';
import { atan, float, length, max, mix, tan, uniform, uv, vec2 } from 'three/tsl';

import { frameOf, straightness } from '../cameras/lens.ts';
import type { View } from '../cameras/view.ts';

/** For a point of the bent picture. */
interface Found {
  /** Its place in the straight picture, from 0 to 1 across and up. */
  readonly place: Node<'vec2'>;
  /** The share of the light that reaches the sensor there. */
  readonly light: Node<'float'>;
}

/** The lens as numbers on the graphics card, which each picture may change. */
export class LensMap {
  readonly #bend = uniform(0);
  readonly #k = uniform(1);
  readonly #aspect = uniform(1);
  readonly #shown = uniform(1);
  readonly #drawn = uniform(1);

  /**
   * Sets the lens of `view` for a picture `aspect` times as wide as high. Returns the angle from bottom
   * to top that the straight picture has to see for it, in degrees.
   */
  set(view: Pick<View, 'bend' | 'fovDeg'>, aspect: number): number {
    // A spring that fades from one camera to the next may pass its goal by a little.
    const bend = Math.min(Math.max(view.bend, 0), 1);
    const k = straightness(bend);
    const { shown, drawn } = frameOf(view.fovDeg, aspect, k);
    this.#bend.value = bend;
    this.#k.value = k;
    this.#aspect.value = aspect;
    this.#shown.value = shown;
    this.#drawn.value = drawn;
    return (Math.atan(drawn) * 360) / Math.PI;
  }

  /** How much the lens bends straight lines, from 0 to 1. */
  get bend(): Node<'float'> {
    return this.#bend;
  }

  /** Each point looks up the straight picture at the same angle from the middle. */
  find(): Found {
    const k = this.#k;
    const upperRight = vec2(this.#aspect, 1);
    const place = uv().mul(2).sub(1).mul(upperRight).mul(this.#shown);
    const radius = max(length(place), 1e-6);
    const straight = tan(atan(k.mul(radius)).div(k));
    const stretch = straight.div(radius);
    const there = place.mul(stretch).div(upperRight.mul(this.#drawn));
    // Eq. (CAM-4), with the sine and cosine written with the tangent.
    const light = stretch
      .div(straight.mul(straight).add(1))
      .div(k.mul(radius).mul(k.mul(radius)).add(1));
    return { place: there.mul(0.5).add(0.5), light: mix(float(1), light, this.#bend) };
  }
}
