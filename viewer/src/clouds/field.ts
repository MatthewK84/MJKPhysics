/** Where clouds are, how thick, and how much sunlight comes through to a place (#65). */
import {
  Fn,
  Loop,
  float,
  max,
  mix,
  renderGroup,
  screenUV,
  smoothstep,
  texture,
  texture3D,
  uniform,
  vec3,
  vec4,
} from 'three/tsl';
import {
  LinearFilter,
  MeshBasicNodeMaterial,
  QuadMesh,
  RenderTarget,
  RepeatWrapping,
  Vector2,
  Vector3,
} from 'three/webgpu';
import type { Node, WebGPURenderer } from 'three/webgpu';

import type { RenderVector } from '../frames.ts';
import type { MapVector } from '../downwash/wash.ts';
import { BASE_M, DEPTH_M, LOST, neededFor } from './cover.ts';
import type { CloudName } from './cover.ts';
import type { CloudNoise } from './noise.ts';

type Float = Node<'float'>;
type Vec3 = Node<'vec3'>;

/** The clouds begin again after this far, and the blocks of noise after these, in meters. */
export const FIELD_M = 19_200;
const SHAPE_M = 3200;
const DETAIL_M = 600;
/** The most that is cut out of a cloud's rim. */
const CUT = 0.55;
/** Points along each side of the picture of shadows, and steps through the clouds for each. */
const SHADOW_POINTS = 512;
const SHADOW_STEPS = 32;
/** The lowest sun, as a sine, whose light is followed on its slanted way. A lower one is taken as this. */
const LOWEST = 0.1;
/** Drops send 85% more light on ahead than back. */
const FORWARD = 0.85;

export class CloudField {
  readonly #noise: CloudNoise;
  // In the group that three.js keeps up to date for things that have not changed themselves too.
  readonly #needed = uniform(new Vector2(...neededFor('none'))).setGroup(renderGroup);
  /** How far the wind has carried the clouds, to the east and up the picture's z, in meters. */
  readonly #drift = uniform(new Vector2()).setGroup(renderGroup);
  readonly #sun = uniform(new Vector3(0, 1, 0)).setGroup(renderGroup);
  readonly #shadows: RenderTarget;
  readonly #quad: QuadMesh;

  constructor(noise: CloudNoise) {
    this.#noise = noise;
    this.#shadows = new RenderTarget(SHADOW_POINTS, SHADOW_POINTS, {
      minFilter: LinearFilter,
      magFilter: LinearFilter,
      depthBuffer: false,
    });
    const { texture: picture } = this.#shadows;
    [picture.wrapS, picture.wrapT] = [RepeatWrapping, RepeatWrapping];
    const material = new MeshBasicNodeMaterial();
    material.fragmentNode = vec4(vec3(this.#throughAt(screenUV.mul(FIELD_M))), 1);
    this.#quad = new QuadMesh(material);
  }

  /** Has other clouds in the sky, and works out their shadows, with the sun in the direction `sun`. */
  show(renderer: WebGPURenderer, clouds: CloudName, sun: RenderVector): void {
    this.#needed.value.set(...neededFor(clouds));
    this.#sun.value.set(sun[0], Math.max(sun[1], LOWEST), sun[2]).normalize();
    const before = renderer.getRenderTarget();
    renderer.setRenderTarget(this.#shadows);
    this.#quad.render(renderer);
    renderer.setRenderTarget(before);
  }

  /** Puts the clouds where a wind has carried them that went `north` and `east` meters. */
  drift([north, east]: MapVector): void {
    this.#drift.value.set(east % FIELD_M, -north % FIELD_M);
  }

  /** The share of light lost in a meter at a `place` on the screen's axes. Without `isFine` rims are smooth. */
  lostAt(place: Vec3, isFine: boolean): Float {
    return this.#lostIn(
      vec3(place.x.sub(this.#drift.x), place.y, place.z.sub(this.#drift.y)),
      isFine,
    );
  }

  /** The share of the sun's light that comes through the clouds to a `place`. */
  sunAt(place: Vec3): Float {
    const up = float(BASE_M).sub(place.y);
    const seen = place.xz.add(this.#sun.xz.div(this.#sun.y).mul(up)).sub(this.#drift);
    return texture(this.#shadows.texture, seen.div(FIELD_M), 0).x;
  }

  /** The same at a place that moves with the clouds. */
  #lostIn(place: Vec3, isFine: boolean): Float {
    const { shape, detail } = this.#noise;
    const height = place.y.sub(BASE_M).div(DEPTH_M).toVar();
    const hills = texture3D(shape, vec3(place.xz.div(FIELD_M), float(0.5)), 0).y;
    const cover = smoothstep(this.#needed.x, this.#needed.y, hills).toVar();
    // Flat below, round above, and thicker clouds are taller.
    const top = mix(0.25, 1, cover);
    const profile = smoothstep(0, 0.07, height).mul(smoothstep(top, top.mul(0.4), height));
    const billows = texture3D(shape, place.xzy.div(SHAPE_M), 0).x.mul(profile);
    const bare = cover.oneMinus();
    const body = max(billows.sub(bare), 0).div(max(cover, 1e-3)).mul(cover);
    if (!isFine) {
      return body.mul(LOST);
    }
    const cut = texture3D(detail, place.xzy.div(DETAIL_M), 0).x.oneMinus().mul(CUT);
    return max(body.sub(cut.mul(body.oneMinus())), 0).mul(LOST);
  }

  /** The share of sunlight that gets through where its way crosses the bottom of the clouds at `at`. */
  #throughAt(at: Node<'vec2'>): Float {
    return Fn((): Float => {
      const stepM = float(DEPTH_M / SHADOW_STEPS)
        .div(this.#sun.y)
        .toVar();
      const place = vec3(at.x, BASE_M, at.y).toVar();
      const lost = float(0).toVar();
      Loop(SHADOW_STEPS, () => {
        place.addAssign(vec3(this.#sun).mul(stepM));
        lost.addAssign(this.#lostIn(place, true).mul(stepM));
      });
      return through(lost);
    })();
  }
}

/**
 * The share of light that gets through a cloud that takes `lost` powers of e of a straight ray. Most of what drops
 * turn aside still goes on ahead: C. F. Bohren, "Multiple scattering of light and some of its observable
 * consequences", American Journal of Physics 55, 1987. Eq. (CLOUD-1).
 */
function through(lost: Float): Float {
  return lost
    .mul(0.75 * (1 - FORWARD))
    .add(1)
    .reciprocal();
}
