/** Draws simple things whose light is known, with each effect, for effects.spec.ts (#66). */
import {
  Color,
  DataUtils,
  HalfFloatType,
  HemisphereLight,
  LinearSRGBColorSpace,
  Mesh,
  MeshBasicNodeMaterial,
  MeshLambertNodeMaterial,
  NoToneMapping,
  PerspectiveCamera,
  PlaneGeometry,
  RenderTarget,
  Scene,
  SphereGeometry,
} from 'three/webgpu';
import type { WebGPURenderer } from 'three/webgpu';
import { fract, positionLocal, step, vec3 } from 'three/tsl';

import '../../../src/styles/tokens.css';
import { daylightCalled } from '../../../src/light/presets.ts';
import { startRenderer } from '../../../src/outdoors.ts';
import type { Effects } from '../../../src/picture/effects.ts';
import { PicturePipeline } from '../../../src/picture/pipeline.ts';
import { qualityOf } from '../../../src/quality/tiers.ts';
import type { EffectsSeen } from './results.ts';

const WIDTH = 384;
const HEIGHT = 256;
const AWAY_M = 2;
/** From the middle to the picture's upper edge, in meters, for things `AWAY_M` away. */
const UP_M = 0.5;
const FOV_DEG = (Math.atan(UP_M / AWAY_M) * 360) / Math.PI;
/** How large a point of the picture is there, in meters. */
const POINT_M = (2 * UP_M) / HEIGHT;
const PLAIN: Effects = { edges: 'rough', occlusionSamples: 0, glare: false };
const HISTORY: Effects = { ...PLAIN, edges: 'history' };
/** Pictures until those before the first no longer show. */
const SETTLED = 40;

/** Meters right of the middle and above it. */
type Place = readonly [number, number];

const places: readonly Place[] = Array.from({ length: WIDTH * HEIGHT }, (_, point) => [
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

/** Draws `count` pictures of things with `effects`, `move` before each, and returns the last's light. */
async function drawn(
  renderer: WebGPURenderer,
  scene: Scene,
  effects: Effects,
  move: (picture: number) => void = (): void => undefined,
): Promise<Float64Array> {
  const camera = new PerspectiveCamera(FOV_DEG, WIDTH / HEIGHT, 0.1, 10);
  camera.position.z = AWAY_M;
  const target = new RenderTarget(WIDTH, HEIGHT, { type: HalfFloatType });
  const pipeline = new PicturePipeline(renderer, scene, camera, effects);
  renderer.setRenderTarget(target);
  for (let picture = 0; picture < SETTLED; picture += 1) {
    await new Promise(requestAnimationFrame);
    move(picture);
    pipeline.render({ bend: 0, fovDeg: FOV_DEG }, () => undefined);
  }
  return lightIn(renderer, target);
}

function mean(values: readonly number[]): number {
  return values.reduce((sum, value) => sum + value, 0) / values.length;
}

/** The mean of `light` where `isThere`. */
function meanWhere(light: Float64Array, isThere: (place: Place) => boolean): number {
  return mean(places.flatMap((place, point) => (isThere(place) ? [light[point] ?? 0] : [])));
}

function wall(material: MeshLambertNodeMaterial | MeshBasicNodeMaterial): Mesh {
  return new Mesh(new PlaneGeometry(4, 4), material);
}

/** The light on a wall beside a ball that touches it, when as much comes from everywhere. */
async function shadeOfBall(renderer: WebGPURenderer): Promise<EffectsSeen['shade']> {
  const radiusM = 0.1;
  const scene = new Scene();
  const matte = new MeshLambertNodeMaterial({ color: new Color(0.5, 0.5, 0.5) });
  const ball = new Mesh(new SphereGeometry(radiusM, 48, 32), matte);
  ball.position.z = radiusM;
  scene.add(new HemisphereLight(0xffffff, 0xffffff, 3), wall(matte), ball);
  const { occlusionSamples } = qualityOf('high');
  const light = await drawn(renderer, scene, { ...HISTORY, occlusionSamples });
  const around = (radii: number): number =>
    meanWhere(light, ([right, up]) => Math.abs(Math.hypot(right, up) / radiusM - radii) < 0.06);
  const open = meanWhere(light, ([right, up]) => Math.hypot(right, up) > 0.5);
  return [1.4, 1.7, 2, 3].map((radii) => ({ radii, light: around(radii) / open }));
}

const STRIPES = { slant: 0.31, perM: 23.7, dark: 0.2, bright: 0.8 } as const;

function stripes(): Mesh {
  const { slant, perM, dark, bright } = STRIPES;
  const material = new MeshBasicNodeMaterial();
  const across = positionLocal.x.add(positionLocal.y.mul(slant)).mul(perM).add(100);
  const light = step(0.5, fract(across))
    .mul(bright - dark)
    .add(dark);
  material.colorNode = vec3(light);
  return wall(material);
}

/** What a point of the picture of the stripes should be: the mean of 8 × 8 places in it. */
function exactStripes([right, up]: Place): number {
  const { slant, perM, dark, bright } = STRIPES;
  const within = Array.from({ length: 64 }, (_, sample) => {
    const x = right + (((sample % 8) + 0.5) / 8 - 0.5) * POINT_M;
    const y = up + ((Math.floor(sample / 8) + 0.5) / 8 - 0.5) * POINT_M;
    const across = (x + y * slant) * perM + 100;
    return across % 1 >= 0.5 ? bright : dark;
  });
  return mean(within);
}

async function edgesOf(renderer: WebGPURenderer): Promise<EffectsSeen['edges']> {
  const scene = new Scene();
  scene.add(stripes());
  const exact = places.map(exactStripes);
  const off = (light: Float64Array): number =>
    mean(exact.map((value, point) => Math.abs(value - (light[point] ?? 0))));
  return {
    rough: off(await drawn(renderer, scene, PLAIN)),
    history: off(await drawn(renderer, scene, HISTORY)),
  };
}

const BAR = { halfLengthM: 0.4, halfWidthM: 0.03, opacity: 0.6, light: 0.02 } as const;

/** Whether a bar that has turned `rad` is at a place, not counting its edges. */
function isUnderBar([right, up]: Place, rad: number, marginM: number): boolean {
  const along = right * Math.cos(rad) + up * Math.sin(rad);
  const across = up * Math.cos(rad) - right * Math.sin(rad);
  return Math.abs(along) < BAR.halfLengthM + marginM && Math.abs(across) < BAR.halfWidthM + marginM;
}

/** A dark bar, as transparent as a propeller, that turns `stepRad` with each picture. */
async function trailOf(
  renderer: WebGPURenderer,
  stepRad: number,
): Promise<EffectsSeen['trails'][0]> {
  const scene = new Scene();
  const plain = await drawn(renderer, scene.add(stripes()), HISTORY);
  const bar = new Mesh(
    new PlaneGeometry(2 * BAR.halfLengthM, 2 * BAR.halfWidthM),
    new MeshBasicNodeMaterial({
      color: new Color(BAR.light, BAR.light, BAR.light),
      transparent: true,
      opacity: BAR.opacity,
      depthWrite: false,
    }),
  );
  bar.position.z = 0.001;
  scene.add(bar);
  const light = await drawn(renderer, scene, HISTORY, (picture) => {
    bar.rotation.z = picture * stepRad;
  });
  const nowRad = (SETTLED - 1) * stepRad;
  const isNow = (place: Place): boolean => isUnderBar(place, nowRad, -2 * POINT_M);
  const wasThere = (place: Place): boolean =>
    isUnderBar(place, nowRad - stepRad, -2 * POINT_M) && !isUnderBar(place, nowRad, 2 * POINT_M);
  const covered = 1 - BAR.opacity + (BAR.opacity * BAR.light) / meanWhere(plain, isNow);
  return {
    left: 1 - meanWhere(light, wasThere) / meanWhere(plain, wasThere),
    shown: (1 - meanWhere(light, isNow) / meanWhere(plain, isNow)) / (1 - covered),
  };
}

/** A square as bright as a reflection of the sun, in the dark. */
async function glareOf(renderer: WebGPURenderer): Promise<EffectsSeen['glare']> {
  const halfM = 0.02;
  const scene = new Scene();
  const spot = new MeshBasicNodeMaterial({ color: new Color(1000, 1000, 1000) });
  scene.add(new Mesh(new PlaneGeometry(2 * halfM, 2 * halfM), spot));
  const total = (light: Float64Array): number => light.reduce((sum, value) => sum + value, 0);
  const inSpot = ([right, up]: Place): boolean =>
    Math.max(Math.abs(right), Math.abs(up)) < halfM + POINT_M;
  const plain = await drawn(renderer, scene, PLAIN);
  const light = await drawn(renderer, scene, { ...PLAIN, glare: true });
  return {
    total: total(light) / total(plain),
    kept: meanWhere(light, inSpot) / meanWhere(plain, inSpot),
  };
}

async function run(): Promise<EffectsSeen> {
  const canvas = document.querySelector('canvas');
  if (canvas === null) {
    throw new Error('no canvas');
  }
  const renderer = await startRenderer(canvas, daylightCalled('noon'), {
    forceWebGl2: true,
    quality: { ...qualityOf('low') },
    timing: false,
  });
  renderer.setSize(WIDTH, HEIGHT, false);
  // The light itself, not what a screen would need.
  Object.assign(renderer, { toneMapping: NoToneMapping, outputColorSpace: LinearSRGBColorSpace });
  return {
    shade: await shadeOfBall(renderer),
    edges: await edgesOf(renderer),
    trails: [await trailOf(renderer, 0.9), await trailOf(renderer, 0.2)],
    glare: await glareOf(renderer),
  };
}

const result = document.querySelector('#result');
run()
  .then((answer) => result?.replaceChildren(JSON.stringify(answer)))
  .catch((error: unknown) => result?.replaceChildren(JSON.stringify({ error: String(error) })));
