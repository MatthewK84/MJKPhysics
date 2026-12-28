/** Measures the light that the air puts before black cards, for air.spec.ts (#64). */
import {
  LinearSRGBColorSpace,
  Mesh,
  MeshBasicNodeMaterial,
  LinearToneMapping,
  PerspectiveCamera,
  PlaneGeometry,
} from 'three/webgpu';
import type { WebGPURenderer } from 'three/webgpu';

import '../../../src/styles/tokens.css';
import { Outdoors, startRenderer } from '../../../src/outdoors.ts';
import { qualityOf } from '../../../src/quality/tiers.ts';
import { AIR_CASES } from '../air-cases.ts';
import type { AirCase } from '../air-cases.ts';
import { HEIGHT, WIDTH, levels } from './picture.ts';
import type { AirLight } from './results.ts';

/** The card fills this much more than the picture. */
const MARGIN = 1.2;
const FOV_DEG = 20;
/** The brightest light that can be measured, in kcd/m². */
const FULL_KCD = 16;

interface Bench {
  readonly renderer: WebGPURenderer;
  readonly canvas: HTMLCanvasElement;
  readonly outdoors: Outdoors;
  readonly camera: PerspectiveCamera;
  readonly card: Mesh;
}

/** The color in the middle of the picture of the card `distanceM` ahead, in kcd/m². */
async function lightAt(bench: Bench, distanceM: number): Promise<readonly number[]> {
  const { renderer, canvas, outdoors, camera, card } = bench;
  const height = 2 * distanceM * Math.tan((FOV_DEG * Math.PI) / 360) * MARGIN;
  card.scale.set((height * WIDTH) / HEIGHT, height, 1);
  card.position.copy(camera.position);
  card.quaternion.copy(camera.quaternion);
  card.translateZ(-distanceM);
  await new Promise(requestAnimationFrame);
  renderer.render(outdoors.scene, camera);
  const middle = 4 * ((HEIGHT / 2) * WIDTH + WIDTH / 2);
  return [...levels(canvas).slice(middle, middle + 3)].map((level) => (level / 255) * FULL_KCD);
}

async function measure(bench: Bench, one: AirCase): Promise<AirLight> {
  const { hour, fog, eyeM, azimuthDeg, distancesM } = one;
  bench.outdoors.show({ hour, fog, clouds: 'none' });
  bench.camera.position.set(0, eyeM, 0);
  bench.camera.rotation.set(0, (-azimuthDeg * Math.PI) / 180, 0);
  const lights: (readonly number[])[] = [];
  for (const distanceM of distancesM) {
    lights.push(await lightAt(bench, distanceM));
  }
  const part = (channel: number): number[] => lights.map((light) => light[channel] ?? NaN);
  return { red: part(0), green: part(1), blue: part(2) };
}

async function run(): Promise<readonly AirLight[]> {
  const canvas = document.querySelector('canvas');
  if (canvas === null) {
    throw new Error('no canvas');
  }
  const quality = qualityOf('low');
  const renderer = await startRenderer(canvas, { forceWebGl2: true, quality, timing: false });
  renderer.setSize(WIDTH, HEIGHT, false);
  renderer.outputColorSpace = LinearSRGBColorSpace;
  renderer.toneMapping = LinearToneMapping;
  renderer.toneMappingExposure = 1 / FULL_KCD;
  const outdoors = new Outdoors(renderer, quality);
  outdoors.ground.mesh.visible = false;
  outdoors.markers.visible = false;
  const material = new MeshBasicNodeMaterial({ color: 'black' });
  const card = new Mesh(new PlaneGeometry(1, 1), material);
  outdoors.scene.add(card);
  const camera = new PerspectiveCamera(FOV_DEG, WIDTH / HEIGHT, 1, 60_000);
  const bench = { renderer, canvas, outdoors, camera, card };
  const lights: AirLight[] = [];
  for (const one of AIR_CASES) {
    lights.push(await measure(bench, one));
  }
  return lights;
}

const result = document.querySelector('#result');
run()
  .then((answer) => result?.replaceChildren(JSON.stringify(answer)))
  .catch((error: unknown) => result?.replaceChildren(JSON.stringify({ error: String(error) })));
