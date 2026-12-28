/** The light of the clouds along a line of sight, step by step (#65). */
import {
  Break,
  Fn,
  If,
  Loop,
  dot,
  exp,
  float,
  max,
  min,
  mix,
  smoothstep,
  uniform,
  vec3,
  vec4,
} from 'three/tsl';
import { Vector3 } from 'three/webgpu';
import type { Node } from 'three/webgpu';

import type { RenderVector } from '../frames.ts';
import { LOST_AT_GROUND } from '../sky/air.ts';
import type { ClearSky } from '../sky/clear-sky.ts';
import { colorOf } from '../sky/color.ts';
import { GROUND_ALBEDO } from '../sky/ray.ts';
import { BASE_M, DEPTH_M } from './cover.ts';
import type { CloudField } from './field.ts';

type Float = Node<'float'>;
type Vec3 = Node<'vec3'>;

/** The flattest line of sight that is followed, as a sine: clouds near the horizon are lost in the haze. */
const FLATTEST = 0.015;
/** Clouds this far away begin to fade, and are gone, in meters. */
const FADES_M = [30_000, 70_000] as const;
/** The longest step, in meters. */
const LONGEST_M = 260;
/** Steps toward the sun, each twice as long as the one before, and the first of them in meters. */
const SUN_STEPS = 5;
const FIRST_SUN_STEP_M = 25;
/** Drops send light on ahead, and a little of it back: the two lobes and the share of the first. */
const LOBES = { ahead: 0.8, back: -0.25, share: 0.75 } as const;
/** How bright light that was turned many times is, against light turned once to all sides, and how it fades. */
const TURNED = { strength: 3, fades: 0.12 } as const;
/** When less than this gets through, what is behind does not matter. */
const HIDDEN = 0.01;

/** L. G. Henyey and J. L. Greenstein's share of light turned by an angle of cosine `turn`. */
function lobe(turn: Float, g: number): Float {
  const near = float(1 + g * g).sub(turn.mul(2 * g));
  return float((1 - g * g) / (4 * Math.PI)).div(near.pow(1.5));
}

/** The light that falls on clouds, and what they look like from below. */
export class CloudLight {
  readonly #field: CloudField;
  readonly #sun = uniform(new Vector3(0, 1, 0));
  readonly #sunKlx = uniform(new Vector3());
  /** Luminance of the sky above and of the ground below, in kcd/m². */
  readonly #above = uniform(new Vector3());
  readonly #below = uniform(new Vector3());

  constructor(field: CloudField) {
    this.#field = field;
  }

  /** Has the light of `sky` fall on them, with the sun in the direction `sun`. */
  show(sky: ClearSky, sun: RenderVector): void {
    this.#sun.value.set(...sun);
    this.#sunKlx.value.set(...sky.sunKlx);
    this.#above.value.set(...colorOf((part) => sky.skyKlx[part] / Math.PI));
    this.#below.value.set(...colorOf((part) => (GROUND_ALBEDO * sky.groundKlx[part]) / Math.PI));
  }

  /**
   * The clouds seen from `eye` in the direction `away`, of length 1, in front of a sky with `haze` at the
   * horizon: their light, and the share of what is behind that shows through. `early` from 0 to 1 is where in
   * the first of `steps` steps the way begins.
   */
  seen(eye: Vec3, away: Vec3, haze: Vec3, early: Float, steps: number): Node<'vec4'> {
    return Fn((): Node<'vec4'> => {
      const up = max(away.y, FLATTEST).toVar();
      const startM = max(float(BASE_M).sub(eye.y).div(up), 0).toVar();
      const endM = max(
        float(BASE_M + DEPTH_M)
          .sub(eye.y)
          .div(up),
        0,
      );
      const stepM = min(endM.sub(startM).div(steps), LONGEST_M).toVar();
      const light = vec3(0).toVar();
      const left = float(1).toVar();
      const wayM = startM.add(stepM.mul(early)).toVar();
      const seenAtM = float(0).toVar();
      const turn = dot(away, vec3(this.#sun)).toVar();
      const ahead = lobe(turn, LOBES.ahead).mul(LOBES.share);
      const once = ahead.add(lobe(turn, LOBES.back).mul(1 - LOBES.share)).toVar();
      If(away.y.greaterThan(FLATTEST), () => {
        Loop(steps, () => {
          const place = eye.add(away.mul(wayM)).toVar();
          const lost = this.#field.lostAt(place, true).toVar();
          If(lost.greaterThan(1e-5), () => {
            const through = exp(lost.mul(stepM).negate()).toVar();
            const taken = left.mul(through.oneMinus()).toVar();
            light.addAssign(this.#lightAt(place, once).mul(taken));
            seenAtM.addAssign(wayM.mul(taken));
            left.mulAssign(through);
          });
          If(left.lessThan(HIDDEN), () => {
            Break();
          });
          wayM.addAssign(stepM);
        });
      });
      const covered = left.oneMinus().toVar();
      const farM = seenAtM.div(max(covered, 1e-4));
      const near = smoothstep(FADES_M[1], FADES_M[0], farM);
      const clear = airTo(eye.y, up, farM);
      const own = light.mul(clear).add(haze.mul(clear.oneMinus()).mul(covered));
      return vec4(own.mul(near), covered.mul(near).oneMinus());
    })();
  }

  /** The light that a part of a cloud at `place` sends to the eye, for each part of light that it takes. */
  #lightAt(place: Vec3, once: Float): Vec3 {
    const lost = float(0).toVar();
    const stepM = float(FIRST_SUN_STEP_M).toVar();
    const way = place.toVar();
    Loop(SUN_STEPS, () => {
      way.addAssign(vec3(this.#sun).mul(stepM));
      lost.addAssign(this.#field.lostAt(way, false).mul(stepM));
      stepM.mulAssign(2);
    });
    const direct = exp(lost.negate()).mul(once);
    const turned = exp(lost.mul(-TURNED.fades)).mul(TURNED.strength / (4 * Math.PI));
    const height = place.y.sub(BASE_M).div(DEPTH_M).clamp(0, 1);
    const around = mix(vec3(this.#below), vec3(this.#above), height.mul(0.6).add(0.3));
    return vec3(this.#sunKlx).mul(direct.add(turned)).add(around);
  }
}

/** The share of each color that the air leaves on a way of `farM` from `fromM` up, at a slope of sine `up`. */
function airTo(fromM: Float, up: Float, farM: Float): Vec3 {
  const { air, airHeightKm, haze, hazeHeightKm } = LOST_AT_GROUND;
  const [fromKm, farKm] = [fromM.div(1000), farM.div(1000)];
  /** How far through air as dense as at the ground it would be. */
  const asAtGround = (heightKm: number): Float => {
    const low = exp(fromKm.div(-heightKm));
    const high = exp(fromKm.add(farKm.mul(up)).div(-heightKm));
    return low.sub(high).mul(heightKm).div(up);
  };
  const byAir = vec3(...air).mul(asAtGround(airHeightKm));
  const byHaze = vec3(...haze).mul(asAtGround(hazeHeightKm));
  return exp(byAir.add(byHaze).negate());
}
