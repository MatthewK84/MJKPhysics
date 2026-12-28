/** Draws the scene as a camera with a lens sees it, with the effects of a level of quality (#66). */
import { PerspectiveCamera, RenderPipeline } from 'three/webgpu';
import type { Node, Scene, WebGPURenderer } from 'three/webgpu';
import { uv, vec3, vec4 } from 'three/tsl';

import type { View } from '../cameras/view.ts';
import { drawn } from './effects.ts';
import type { Effects, Lookup, Shot } from './effects.ts';
import { LensMap } from './lens-map.ts';
import { Focus, Motion } from './spread.ts';
import { SHARP } from './taken.ts';
import type { Taken } from './taken.ts';

/**
 * How many times as wide the straight picture is as the one shown, in points, for a bent lens. The
 * middle of the picture is enlarged, so without more points it would look soft.
 */
const MORE_POINTS = 1.5;
/** A lens that bends less than this moves nothing by a twentieth of a point, on a 4K screen too. */
const LEAST_BEND = 0.0001;

/** The red picture of a small, cheap lens is this much larger than the green one, and the blue one smaller. */
const FRINGE = 0.0015;

/** Each color of `picture` where the lens puts it. */
function withFringes(picture: Lookup, place: Node<'vec2'>, lens: LensMap): Node<'vec3'> {
  const beside = place.sub(0.5).mul(lens.bend).mul(FRINGE);
  return vec3(picture(place.sub(beside)).r, picture(place).g, picture(place.add(beside)).b);
}

/** The way from the scene to the canvas: one for a straight lens, and one for a bent one. */
export class PicturePipeline {
  readonly #renderer: WebGPURenderer;
  readonly #scene: Scene;
  readonly #camera: PerspectiveCamera;
  /** Where the camera is, without the shifts that smooth edges. */
  readonly #steady = new PerspectiveCamera();
  readonly #quality: Effects;
  readonly #lens = new LensMap();
  readonly #motion = new Motion();
  readonly #focus = new Focus();
  /** None if the scene goes straight to the canvas. */
  readonly #straight: RenderPipeline | undefined;
  /** Made the first time a lens bends. */
  #bent: RenderPipeline | undefined;

  constructor(renderer: WebGPURenderer, scene: Scene, camera: PerspectiveCamera, quality: Effects) {
    this.#renderer = renderer;
    this.#scene = scene;
    this.#camera = camera;
    this.#quality = quality;
    const { glare, edges, occlusionSamples, motionSamples, focusSamples } = quality;
    const isPlain =
      !glare && edges !== 'history' && occlusionSamples + motionSamples + focusSamples === 0;
    this.#straight = isPlain ? undefined : this.#straightPipeline();
  }

  /**
   * Draws what the lens of `view` sees from where the camera is. `widen` is given the angle from bottom
   * to top that the camera has to see for it, and sets it.
   */
  render(
    view: Pick<View, 'bend' | 'fovDeg'>,
    widen: (fovDeg: number) => void,
    taken: Taken = SHARP,
  ): void {
    this.#motion.set(taken);
    this.#focus.set(taken);
    if (view.bend >= LEAST_BEND) {
      widen(this.#lens.set(view, this.#camera.aspect));
      this.#bent ??= this.#bentPipeline();
      this.#steady.copy(this.#camera);
      this.#bent.render();
      return;
    }
    widen(view.fovDeg);
    if (this.#straight === undefined) {
      this.#renderer.render(this.#scene, this.#camera);
    } else {
      this.#steady.copy(this.#camera);
      this.#straight.render();
    }
  }

  #shot(pointRatio: number): Shot {
    return {
      scene: this.#scene,
      camera: this.#camera,
      steady: this.#steady,
      pointRatio,
      motion: this.#motion,
      focus: this.#focus,
    };
  }

  #straightPipeline(): RenderPipeline {
    const picture = drawn(this.#shot(1), this.#quality);
    return new RenderPipeline(this.#renderer, vec4(picture(uv()), 1));
  }

  #bentPipeline(): RenderPipeline {
    const { place, light } = this.#lens.find();
    const picture = drawn(this.#shot(MORE_POINTS), this.#quality);
    const seen = this.#quality.fringes ? withFringes(picture, place, this.#lens) : picture(place);
    return new RenderPipeline(this.#renderer, vec4(seen.mul(light), 1));
  }
}
