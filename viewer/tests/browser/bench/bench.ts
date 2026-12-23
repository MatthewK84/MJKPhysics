/**
 * Draws the viewer's outdoors and measures what comes out, for light.spec.ts (#35).
 *
 * `?measure=card` lights a gray card with the sky and with the sun. `?measure=shadow` moves a
 * camera past the shadow of a vehicle the size of a Crazyflie. The answer is JSON in `#result`.
 */
import {
  LinearToneMapping,
  Mesh,
  MeshPhysicalNodeMaterial,
  PerspectiveCamera,
  PlaneGeometry,
  Vector3,
} from 'three/webgpu';
import type { Group, WebGPURenderer } from 'three/webgpu';

import '../../../src/styles/tokens.css';
import { toRenderPosition } from '../../../src/frames.ts';
import { daylightCalled } from '../../../src/light/presets.ts';
import type { Daylight } from '../../../src/light/presets.ts';
import { buildOutdoors, startRenderer } from '../../../src/outdoors.ts';
import type { Outdoors } from '../../../src/outdoors.ts';
import { sceneColor } from '../../../src/tokens.ts';
import { ARM_M, buildVehicle } from '../../../src/vehicle.ts';
import type { CardLight, ShadowView } from './results.ts';

const WIDTH = 480;
const HEIGHT = 320;
/** Pictures drawn before the first one measured: shaders and shadow maps take a few to be ready. */
const WARM_UP = 5;

/** Between opposite motors of a Crazyflie 2.x, in meters. */
const CRAZYFLIE_M = 0.092;
const VEHICLE_HEIGHT_M = 2;
const VIEWS = 8;
/** The camera's move between two views: not a whole number of points of a shadow map. */
const MOVE_M = 0.00237;
/** A point of the picture this much darker than without the vehicle is in its shadow. */
const HALF_SHADOW = 0.6;

const CARD_ALBEDO = 0.5;

interface Bench {
  readonly renderer: WebGPURenderer;
  readonly canvas: HTMLCanvasElement;
  readonly outdoors: Outdoors;
  readonly camera: PerspectiveCamera;
}

/** Draws the scene in a frame of its own: three.js looks at lights and shadows once a frame. */
async function draw({ renderer, outdoors, camera }: Bench): Promise<void> {
  await new Promise(requestAnimationFrame);
  renderer.render(outdoors.scene, camera);
}

/** Linear luminance from 0 to 1 of each point of the picture as it is now, row by row. */
async function picture(bench: Bench): Promise<Float64Array> {
  await draw(bench);
  const copy = new OffscreenCanvas(WIDTH, HEIGHT).getContext('2d');
  if (copy === null) {
    throw new Error('no 2D canvas');
  }
  copy.drawImage(bench.canvas, 0, 0);
  const { data } = copy.getImageData(0, 0, WIDTH, HEIGHT);
  const linear = (index: number): number => {
    const value = (data[index] ?? 0) / 255;
    return value <= 0.04045 ? value / 12.92 : ((value + 0.055) / 1.055) ** 2.4;
  };
  return Float64Array.from(
    { length: WIDTH * HEIGHT },
    (_, point) =>
      0.2126 * linear(4 * point) + 0.7152 * linear(4 * point + 1) + 0.0722 * linear(4 * point + 2),
  );
}

/** Draws until everything in the scene shows. */
async function warmUp(bench: Bench): Promise<void> {
  for (let drawn = 0; drawn < WARM_UP; drawn += 1) {
    await draw(bench);
  }
}

/** The illuminance on a level card, in kilolux, from its brightness in the middle. */
async function cardIlluminance(bench: Bench, exposure: number): Promise<number> {
  const middle = (await picture(bench))[(HEIGHT / 2) * WIDTH + WIDTH / 2] ?? 0;
  return (middle / exposure / CARD_ALBEDO) * Math.PI;
}

/** Lights a matte card with the sky alone, then with the sun alone. */
async function measureCard(bench: Bench): Promise<CardLight> {
  const { renderer, outdoors, camera } = bench;
  const { scene, sunlight } = outdoors;
  const card = new Mesh(
    new PlaneGeometry(2, 2),
    new MeshPhysicalNodeMaterial({ roughness: 1, specularIntensity: 0 }),
  );
  card.material.color.setScalar(CARD_ALBEDO);
  card.rotation.x = -Math.PI / 2;
  card.position.y = 5;
  scene.add(card);
  camera.position.set(0, 7, 0);
  camera.lookAt(card.position);
  await warmUp(bench);
  const sunKlx = sunlight.lamp.intensity;
  const measure = async (exposure: number): Promise<number> => {
    renderer.toneMapping = LinearToneMapping;
    renderer.toneMappingExposure = exposure;
    return cardIlluminance(bench, exposure);
  };
  sunlight.lamp.intensity = 0;
  const skyKlx = await measure(1 / 8);
  sunlight.lamp.intensity = sunKlx;
  scene.environmentIntensity = 0;
  return { skyKlx, sunKlx: await measure(1 / 32) };
}

/** Where on the ground a point of the picture is, and how much ground it covers, relatively. */
function groundAt(camera: PerspectiveCamera, point: number): { at: Vector3; area: number } {
  const across = ((point % WIDTH) + 0.5) / WIDTH;
  const down = (Math.floor(point / WIDTH) + 0.5) / HEIGHT;
  const ray = new Vector3(2 * across - 1, 1 - 2 * down, 0.5)
    .unproject(camera)
    .sub(camera.position)
    .normalize();
  const distance = -camera.position.y / ray.y;
  const depth = distance * ray.dot(camera.getWorldDirection(new Vector3()));
  return { at: ray.multiplyScalar(distance).add(camera.position), area: depth ** 3 };
}

/** Finds the vehicle's shadow by drawing the ground with and without it. */
async function viewShadow(bench: Bench, vehicle: Group): Promise<ShadowView> {
  const shaded = await picture(bench);
  bench.outdoors.scene.remove(vehicle);
  const plain = await picture(bench);
  bench.outdoors.scene.add(vehicle);
  const inside = Array.from(shaded, (value, point) => ({
    ratio: value / (plain[point] ?? 1),
    point,
  })).filter(({ ratio }) => ratio < HALF_SHADOW);
  const places = inside.map(({ point }) => groundAt(bench.camera, point));
  const total = places.reduce((sum, { area }) => sum + area, 0);
  const easts = places.map(({ at }) => at.x);
  const norths = places.map(({ at }) => -at.z);
  const middle = (values: readonly number[]): number =>
    values.reduce((sum, value, index) => sum + value * (places[index]?.area ?? 0), 0) / total;
  return {
    points: inside.length,
    darkest: Math.min(...inside.map(({ ratio }) => ratio)),
    north: middle(norths),
    east: middle(easts),
    widthM: Math.max(...easts) - Math.min(...easts),
  };
}

/** Watches the shadow from about a meter away while the camera drifts. */
async function measureShadow(
  bench: Bench,
  { altitudeDeg }: Daylight,
): Promise<readonly ShadowView[]> {
  const color = sceneColor('frame');
  const vehicle = buildVehicle({ frame: color, rotor: color, nose: color });
  vehicle.scale.setScalar(CRAZYFLIE_M / (2 * Math.SQRT2 * ARM_M));
  vehicle.position.set(...toRenderPosition([0, 0, -VEHICLE_HEIGHT_M]));
  bench.outdoors.scene.add(vehicle);
  const north = VEHICLE_HEIGHT_M / Math.tan((altitudeDeg * Math.PI) / 180);
  const target = new Vector3(...toRenderPosition([north, 0, 0]));
  const drift = (view: number): void => {
    bench.camera.position.set(0.2 + view * MOVE_M, 0.7, target.z + 0.7 + view * MOVE_M);
    bench.camera.lookAt(target);
  };
  drift(0);
  await warmUp(bench);
  const views: ShadowView[] = [];
  for (let view = 0; view < VIEWS; view += 1) {
    drift(view);
    views.push(await viewShadow(bench, vehicle));
  }
  return views;
}

async function run(): Promise<CardLight | readonly ShadowView[]> {
  const query = new URLSearchParams(location.search);
  const canvas = document.querySelector('canvas');
  if (canvas === null) {
    throw new Error('no canvas');
  }
  const daylight = daylightCalled(query.get('light') ?? 'noon');
  const renderer = await startRenderer(canvas, daylight, true);
  renderer.setSize(WIDTH, HEIGHT, false);
  const camera = new PerspectiveCamera(45, WIDTH / HEIGHT, 0.05, 6000);
  const bench: Bench = { renderer, canvas, camera, outdoors: buildOutdoors(renderer, daylight) };
  return query.get('measure') === 'card' ? measureCard(bench) : measureShadow(bench, daylight);
}

const result = document.querySelector('#result');
run()
  .then((answer) => result?.replaceChildren(JSON.stringify(answer)))
  .catch((error: unknown) => result?.replaceChildren(JSON.stringify({ error: String(error) })));
