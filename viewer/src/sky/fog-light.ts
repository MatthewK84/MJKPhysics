/** Fog as the graphics card works it out: how much is in the way, and how brightly it is lit (#64). */
import { dot, exp, float, max, select, uniform, vec3 } from 'three/tsl';
import { Vector3 } from 'three/webgpu';
import type { Node } from 'three/webgpu';

import type { RenderVector } from '../frames.ts';
import type { ClearSky } from './clear-sky.ts';
import { colorOf } from './color.ts';
import { FOG_HEIGHT_M, fogLost } from './fog.ts';
import type { FogName } from './fog.ts';
import { GROUND_ALBEDO } from './ray.ts';

/** How much more light the drops send on ahead than back. Less than one drop does, as most is turned twice. */
const FORWARD = 0.6;
/** Between heights closer than this, in meters, the fog is as dense as at the middle one. */
const LEVEL_M = 0.5;
/** The flattest line of sight whose end in the sky is reckoned with, as a sine. */
const FLATTEST = 0.001;

/** Cornette and Shanks's share of light turned by an angle of cosine `turn`: Eq. (SKY-2). */
function phase(turn: Node<'float'>): Node<'float'> {
  const g = FORWARD;
  const near = float(1 + g * g).sub(turn.mul(2 * g));
  const whole = ((3 / (8 * Math.PI)) * (1 - g * g)) / (2 + g * g);
  return turn.mul(turn).add(1).mul(whole).div(near.pow(1.5));
}

/** Eq. (SKY-5) on the graphics card. */
function under(heightM: Node<'float'>): Node<'float'> {
  const above = float(1)
    .sub(exp(heightM.div(-FOG_HEIGHT_M)))
    .mul(FOG_HEIGHT_M);
  return select(heightM.lessThan(0), heightM, above);
}

export class FogLight {
  readonly #lost = uniform(0);
  readonly #sun = uniform(new Vector3());
  /** Sunlight on what faces it, and the mean light of the sky and the ground, in klx and kcd/m². */
  readonly #sunlit = uniform(new Vector3());
  readonly #around = uniform(new Vector3());

  /** Has the fog called `fog` lie under `sky`, with the sun in the direction `sun`. */
  show(fog: FogName, sky: ClearSky, sun: RenderVector): void {
    this.#lost.value = fogLost(fog);
    this.#sun.value.set(...sun);
    this.#sunlit.value.set(...sky.sunKlx);
    // A matte surface's light: luminance = color × lux / π. The sky is half of what is around.
    const { skyKlx, groundKlx } = sky;
    this.#around.value.set(
      ...colorOf((part) => (skyKlx[part] + GROUND_ALBEDO * groundKlx[part]) / (2 * Math.PI)),
    );
  }

  /** The light of endless fog in `direction`, of length 1. */
  toward(direction: Node<'vec3'>): Node<'vec3'> {
    const share = phase(dot(direction, vec3(this.#sun)));
    return vec3(this.#sunlit).mul(share).add(vec3(this.#around));
  }

  /** How much fog is between two heights that are `distance` apart, as the power of e that it dims by. */
  between(fromM: Node<'float'>, toM: Node<'float'>, distance: Node<'float'>): Node<'float'> {
    const rise = toM.sub(fromM);
    const isLevel = rise.abs().lessThan(LEVEL_M);
    const middle = max(fromM.add(toM).div(2), 0);
    const sloping = under(toM)
      .sub(under(fromM))
      .div(select(isLevel, 1, rise));
    const share = select(isLevel, exp(middle.div(-FOG_HEIGHT_M)), sloping);
    return share.mul(distance).mul(this.#lost);
  }

  /** The same from a height to the sky, in a direction whose sine above level is `up`. */
  above(fromM: Node<'float'>, up: Node<'float'>): Node<'float'> {
    const left = float(FOG_HEIGHT_M).sub(under(fromM));
    return left.div(max(up, FLATTEST)).mul(this.#lost);
  }
}
