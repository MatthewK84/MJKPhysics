/** Draws the scene through a lens that bends straight lines, and darkens the picture's edge (#38). */
import { HalfFloatType, RenderPipeline, RenderTarget } from 'three/webgpu';
import type { Node, PerspectiveCamera, Scene, WebGPURenderer } from 'three/webgpu';
import { atan, float, length, max, mix, tan, texture, uniform, uv, vec2, vec4 } from 'three/tsl';

import { frameOf, straightness } from './lens.ts';
import type { View } from './view.ts';

/**
 * How many times as wide the straight picture is as the one shown, in points, at a full bend. The
 * middle of the picture is enlarged, so without more points it would look soft.
 */
const MORE_POINTS = 1.5;

/** The nearest number to `value` that differs from `size` by an even one, so both have one middle. */
function centered(value: number, size: number): number {
  return size - 2 * Math.round((size - value) / 2);
}

/** A second way to draw the scene, in two steps: straight, then bent. */
export class LensPass {
  readonly #renderer: WebGPURenderer;
  readonly #target: RenderTarget;
  readonly #pipeline: RenderPipeline;
  readonly #bend = uniform(0);
  readonly #k = uniform(1);
  readonly #aspect = uniform(1);
  readonly #shown = uniform(1);
  readonly #drawn = uniform(1);
  /** The part of the target that is drawn on, across and down. */
  readonly #across = uniform(1);
  readonly #down = uniform(1);

  constructor(renderer: WebGPURenderer) {
    this.#renderer = renderer;
    this.#target = new RenderTarget(1, 1, { type: HalfFloatType, samples: renderer.samples });
    this.#pipeline = new RenderPipeline(renderer, this.#picture());
  }

  /**
   * Draws `scene` as the lens of `view` sees it from where `camera` is. `widen` is given the angle
   * from bottom to top that `camera` has to see for it, and sets it.
   */
  render(
    scene: Scene,
    camera: PerspectiveCamera,
    view: Pick<View, 'bend' | 'fovDeg'>,
    widen: (fovDeg: number) => void,
  ): void {
    // A spring that fades from one camera to the next may pass its goal by a little.
    const bend = Math.min(Math.max(view.bend, 0), 1);
    const k = straightness(bend);
    const { shown, drawn } = frameOf(view.fovDeg, camera.aspect, k);
    this.#bend.value = bend;
    this.#k.value = k;
    this.#aspect.value = camera.aspect;
    this.#shown.value = shown;
    this.#drawn.value = drawn;
    this.#fit(bend);
    widen((Math.atan(drawn) * 360) / Math.PI);
    this.#renderer.setRenderTarget(this.#target);
    this.#renderer.render(scene, camera);
    this.#renderer.setRenderTarget(null);
    this.#pipeline.render();
  }

  /**
   * Chooses how much of the target to draw on: as many points as the canvas has for a straight lens,
   * and more the more it bends. The target itself keeps its size, since a new one takes time.
   */
  #fit(bend: number): void {
    const { width, height } = this.#renderer.domElement;
    const [fullWidth, fullHeight] = [width, height].map((size) =>
      centered(Math.ceil(size * MORE_POINTS), size),
    );
    if (fullWidth === undefined || fullHeight === undefined) {
      return;
    }
    if (this.#target.width !== fullWidth || this.#target.height !== fullHeight) {
      this.#target.setSize(fullWidth, fullHeight);
    }
    const more = 1 + (MORE_POINTS - 1) * bend;
    const across = Math.min(centered(width * more, width), fullWidth);
    const down = Math.min(centered(height * more, height), fullHeight);
    // In the middle, up and down are alike, whichever way the graphics interface counts rows.
    const corner = [(fullWidth - across) / 2, (fullHeight - down) / 2] as const;
    this.#target.viewport.set(...corner, across, down);
    this.#target.scissor.set(...corner, across, down);
    this.#across.value = across / fullWidth;
    this.#down.value = down / fullHeight;
  }

  /** The bent picture: each point looks up the straight one at the same angle from the middle. */
  #picture(): Node<'vec4'> {
    const k = this.#k;
    const upperRight = vec2(this.#aspect, 1);
    const place = uv().mul(2).sub(1).mul(upperRight).mul(this.#shown);
    const radius = max(length(place), 1e-6);
    const straight = tan(atan(k.mul(radius)).div(k));
    const stretch = straight.div(radius);
    const there = place.mul(stretch).div(upperRight.mul(this.#drawn));
    const part = vec2(this.#across, this.#down);
    const color = texture(this.#target.texture, there.mul(part).mul(0.5).add(0.5));
    // Eq. (CAM-4), with the sine and cosine written with the tangent.
    const light = stretch
      .div(straight.mul(straight).add(1))
      .div(k.mul(radius).mul(k.mul(radius)).add(1));
    return vec4(color.rgb.mul(mix(float(1), light, this.#bend)), 1);
  }
}
