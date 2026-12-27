/** Draws the scene as a camera with a lens sees it, with the effects of a level of quality (#66). */
import { PerspectiveCamera, RenderPipeline } from 'three/webgpu';
import type { Scene, WebGPURenderer } from 'three/webgpu';
import { uv, vec4 } from 'three/tsl';

import type { View } from '../cameras/view.ts';
import { drawn } from './effects.ts';
import type { Effects, Shot } from './effects.ts';
import { LensMap } from './lens-map.ts';

/**
 * How many times as wide the straight picture is as the one shown, in points, for a bent lens. The
 * middle of the picture is enlarged, so without more points it would look soft.
 */
const MORE_POINTS = 1.5;
/** A lens that bends less than this moves nothing by a twentieth of a point, on a 4K screen too. */
const LEAST_BEND = 0.0001;

/** The way from the scene to the canvas: one for a straight lens, and one for a bent one. */
export class PicturePipeline {
  readonly #renderer: WebGPURenderer;
  readonly #scene: Scene;
  readonly #camera: PerspectiveCamera;
  /** Where the camera is, without the shifts that smooth edges. */
  readonly #steady = new PerspectiveCamera();
  readonly #quality: Effects;
  readonly #lens = new LensMap();
  /** None if the scene goes straight to the canvas. */
  readonly #straight: RenderPipeline | undefined;
  /** Made the first time a lens bends. */
  #bent: RenderPipeline | undefined;

  constructor(renderer: WebGPURenderer, scene: Scene, camera: PerspectiveCamera, quality: Effects) {
    this.#renderer = renderer;
    this.#scene = scene;
    this.#camera = camera;
    this.#quality = quality;
    const isPlain = !quality.glare && quality.occlusionSamples === 0 && quality.edges !== 'history';
    this.#straight = isPlain ? undefined : this.#straightPipeline();
  }

  /**
   * Draws what the lens of `view` sees from where the camera is. `widen` is given the angle from bottom
   * to top that the camera has to see for it, and sets it.
   */
  render(view: Pick<View, 'bend' | 'fovDeg'>, widen: (fovDeg: number) => void): void {
    if (view.bend >= LEAST_BEND) {
      widen(this.#lens.set(view, this.#camera.aspect));
      this.#bent ??= this.#bentPipeline();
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
    return { scene: this.#scene, camera: this.#camera, steady: this.#steady, pointRatio };
  }

  #straightPipeline(): RenderPipeline {
    const picture = drawn(this.#shot(1), this.#quality);
    return new RenderPipeline(this.#renderer, vec4(picture(uv()), 1));
  }

  #bentPipeline(): RenderPipeline {
    const { place, light } = this.#lens.find();
    const picture = drawn(this.#shot(MORE_POINTS), this.#quality);
    return new RenderPipeline(this.#renderer, vec4(picture(place).mul(light), 1));
  }
}
