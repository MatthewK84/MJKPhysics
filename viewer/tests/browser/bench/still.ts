/** Draws simple things until their picture no longer changes, and reads the light of each of its points (#66). */
import {
  DataUtils,
  HalfFloatType,
  LinearSRGBColorSpace,
  NoToneMapping,
  PerspectiveCamera,
  RenderTarget,
} from 'three/webgpu';
import type { Scene, WebGPURenderer } from 'three/webgpu';

import '../../../src/styles/tokens.css';
import { startRenderer } from '../../../src/outdoors.ts';
import type { Effects } from '../../../src/picture/effects.ts';
import { PicturePipeline } from '../../../src/picture/pipeline.ts';
import { SHARP } from '../../../src/picture/taken.ts';
import type { Taken } from '../../../src/picture/taken.ts';
import { qualityOf } from '../../../src/quality/tiers.ts';

export const WIDTH = 384;
export const HEIGHT = 256;
export const AWAY_M = 2;
/** From the middle to the picture's upper edge, in meters, for things `AWAY_M` away. */
const UP_M = 0.5;
const FOV_DEG = (Math.atan(UP_M / AWAY_M) * 360) / Math.PI;
/** How large a point of the picture is there, in meters. */
export const POINT_M = (2 * UP_M) / HEIGHT;
export const PLAIN: Effects = {
  edges: 'rough',
  occlusionSamples: 0,
  glare: false,
  motionSamples: 0,
  focusSamples: 0,
  fringes: false,
};
export const HISTORY: Effects = { ...PLAIN, edges: 'history' };
/** Pictures until those before the first no longer show. */
export const SETTLED = 40;

/** Meters right of the middle and above it. */
export type Place = readonly [number, number];

export const places: readonly Place[] = Array.from({ length: WIDTH * HEIGHT }, (_, point) => [
  ((point % WIDTH) + 0.5 - WIDTH / 2) * POINT_M,
  (HEIGHT / 2 - Math.floor(point / WIDTH) - 0.5) * POINT_M,
]);

/** The light of each point of the picture in `target`, row by row from the top. */
async function lightIn(renderer: WebGPURenderer, target: RenderTarget): Promise<Float64Array> {
  const values = await renderer.readRenderTargetPixelsAsync(target, 0, 0, WIDTH, HEIGHT);
  // WebGL2 has the lowest row first.
  return Float64Array.from({ length: WIDTH * HEIGHT }, (_, point) => {
    const row = HEIGHT - 1 - Math.floor(point / WIDTH);
    return DataUtils.fromHalfFloat(values[4 * (row * WIDTH + (point % WIDTH))] ?? Number.NaN);
  });
}

/** What is drawn, and how. */
export interface Taking {
  readonly scene: Scene;
  readonly effects: Effects;
  /** Moves things before each picture. */
  readonly move?: (picture: number) => void;
  readonly taken?: Taken;
}

/** Draws pictures until the first no longer show, and returns the last's light. */
export async function drawn(
  renderer: WebGPURenderer,
  { scene, effects, move, taken = SHARP }: Taking,
): Promise<Float64Array> {
  const camera = new PerspectiveCamera(FOV_DEG, WIDTH / HEIGHT, 0.1, 10);
  camera.position.z = AWAY_M;
  const target = new RenderTarget(WIDTH, HEIGHT, { type: HalfFloatType });
  const pipeline = new PicturePipeline(renderer, scene, camera, effects);
  renderer.setRenderTarget(target);
  for (let picture = 0; picture < SETTLED; picture += 1) {
    await new Promise(requestAnimationFrame);
    move?.(picture);
    pipeline.render({ bend: 0, fovDeg: FOV_DEG }, () => undefined, taken);
  }
  return lightIn(renderer, target);
}

/** Graphics that give the light itself, not what a screen would need. */
export async function started(forceWebGl2: boolean): Promise<WebGPURenderer> {
  const canvas = document.querySelector('canvas');
  if (canvas === null) {
    throw new Error('no canvas');
  }
  const graphics = { forceWebGl2, quality: qualityOf('low'), timing: false };
  const renderer = await startRenderer(canvas, graphics);
  renderer.setSize(WIDTH, HEIGHT, false);
  Object.assign(renderer, { toneMapping: NoToneMapping, outputColorSpace: LinearSRGBColorSpace });
  return renderer;
}
