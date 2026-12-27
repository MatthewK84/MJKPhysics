/**
 * Draws a vehicle outdoors with one graphics interface, for graphics.spec.ts (#71).
 *
 * The picture is read back from the graphics card's memory and not from the canvas: a browser without a
 * screen shows nothing on a canvas that WebGPU draws on.
 */
import { DataUtils, HalfFloatType, PerspectiveCamera, RenderTarget, Vector3 } from 'three/webgpu';

import '../../../src/styles/tokens.css';
import { loadAirframe } from '../../../src/airframe/load.ts';
import { loadEngine } from '../../../src/engine.ts';
import { daylightCalled } from '../../../src/light/presets.ts';
import { buildOutdoors, startRenderer } from '../../../src/outdoors.ts';
import { builtInFiles } from '../../../src/physics/library.ts';
import { airframeText, scenarioText } from '../../../src/physics/scenario-files.ts';
import { USUAL_TIER, qualityOf } from '../../../src/quality/tiers.ts';
import { airframeColors } from '../../../src/tokens.ts';
import type { GraphicsPicture } from './results.ts';

const SCENARIO = 'x500-hover';
/** WebGPU reads rows whose size is a multiple of 256 bytes. */
const WIDTH = 256;
const HEIGHT = 160;
/** Points along each side of the squares whose light is compared. */
const SQUARE = 8;
/** Pictures drawn before the one that is read: shaders and shadow maps take a few to be ready. */
const WARM_UP = 5;

/** The mean of each square's luminance, row by row from the top, from a target's numbers. */
function squares(values: ArrayLike<number>, isBottomUp: boolean): readonly number[] {
  const across = WIDTH / SQUARE;
  const sums = Array.from({ length: across * (HEIGHT / SQUARE) }, () => 0);
  const part = (index: number): number => DataUtils.fromHalfFloat(values[index] ?? Number.NaN);
  for (let point = 0; point < WIDTH * HEIGHT; point += 1) {
    const light =
      0.2126 * part(4 * point) + 0.7152 * part(4 * point + 1) + 0.0722 * part(4 * point + 2);
    const row = Math.floor(point / WIDTH);
    const down = isBottomUp ? HEIGHT - 1 - row : row;
    const square = Math.floor(down / SQUARE) * across + Math.floor((point % WIDTH) / SQUARE);
    sums[square] = (sums[square] ?? 0) + light / SQUARE ** 2;
  }
  return sums;
}

async function run(): Promise<GraphicsPicture> {
  const canvas = document.querySelector('canvas');
  if (canvas === null) {
    throw new Error('no canvas');
  }
  const wantsWebGl2 = new URLSearchParams(location.search).get('graphics') === 'webgl2';
  const daylight = daylightCalled('noon');
  const quality = qualityOf(USUAL_TIER);
  const renderer = await startRenderer(canvas, daylight, {
    forceWebGl2: wantsWebGl2,
    quality,
    timing: false,
  });
  renderer.setSize(WIDTH, HEIGHT, false);
  const { scene } = buildOutdoors(renderer, daylight, quality);
  const engine = await loadEngine();
  const files = builtInFiles();
  const scenario = scenarioText(files, SCENARIO);
  const shape = engine.airframeShape(
    scenario,
    airframeText(files, SCENARIO, engine.airframeFile(scenario)),
  );
  const { group } = await loadAirframe(shape, airframeColors());
  group.position.set(0, 1, 0);
  scene.add(group);
  const camera = new PerspectiveCamera(45, WIDTH / HEIGHT, 0.05, 6000);
  camera.position.set(0.9, 1.6, 1.6);
  camera.lookAt(new Vector3(0, 0.8, 0));
  const target = new RenderTarget(WIDTH, HEIGHT, { type: HalfFloatType, samples: 4 });
  renderer.setRenderTarget(target);
  for (let drawn = 0; drawn < WARM_UP; drawn += 1) {
    await new Promise(requestAnimationFrame);
    renderer.render(scene, camera);
  }
  const graphics = 'isWebGPUBackend' in renderer.backend ? 'WebGPU' : 'WebGL2';
  const values = await renderer.readRenderTargetPixelsAsync(target, 0, 0, WIDTH, HEIGHT);
  return { graphics, light: squares(values, graphics === 'WebGL2') };
}

const result = document.querySelector('#result');
run()
  .then((answer) => result?.replaceChildren(JSON.stringify(answer)))
  .catch((error: unknown) => result?.replaceChildren(JSON.stringify({ error: String(error) })));
