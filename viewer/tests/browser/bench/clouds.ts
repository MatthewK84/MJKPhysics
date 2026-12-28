/**
 * Measures clouds as numbers, for clouds.spec.ts (#65): how much of the sky they cover, whether their shadows are
 * where they hide the sun, how bright they are, how the wind carries them, and how good the quick picture is.
 *
 * `?graphics=webgl2` says how they are drawn. The answer is JSON in `#result`.
 */
import { float, screenUV, uniform, vec2, vec3, vec4 } from 'three/tsl';
import {
  FloatType,
  MeshBasicNodeMaterial,
  NearestFilter,
  PerspectiveCamera,
  QuadMesh,
  RenderTarget,
  Vector2,
  Vector3,
} from 'three/webgpu';
import type { Node, WebGPURenderer } from 'three/webgpu';

import { Clouds } from '../../../src/clouds/clouds.ts';
import { CLOUD_NAMES } from '../../../src/clouds/cover.ts';
import { CloudField, FIELD_M } from '../../../src/clouds/field.ts';
import { CloudLight } from '../../../src/clouds/march.ts';
import { cloudNoise } from '../../../src/clouds/noise.ts';
import type { CloudNoise } from '../../../src/clouds/noise.ts';
import { sunAt } from '../../../src/light/time-of-day.ts';
import { startRenderer, sunDirection } from '../../../src/outdoors.ts';
import { TIERS, qualityOf } from '../../../src/quality/tiers.ts';
import { Air, ClearSky } from '../../../src/sky/clear-sky.ts';
import type { CloudView, QuickPicture } from './results.ts';

/** The pictures have this many points. */
const [WIDE, HIGH] = [96, 96];
/** Steps through the clouds that leave nothing out. */
const FINE_STEPS = 240;
/** Pictures that a steadied one is made of here. */
const PICTURES = 30;
/** The wind has carried the clouds this far north and east, in meters. */
const CARRIED_M = [900, -2300] as const;

interface Bench {
  readonly renderer: WebGPURenderer;
  readonly noise: CloudNoise;
}

/** The numbers that `values` gives for each point of a picture, whose first row is the highest. */
async function numbersOf(renderer: WebGPURenderer, values: Node<'vec4'>): Promise<Float32Array> {
  const target = new RenderTarget(WIDE, HIGH, {
    type: FloatType,
    minFilter: NearestFilter,
    magFilter: NearestFilter,
  });
  const material = new MeshBasicNodeMaterial();
  material.fragmentNode = values;
  renderer.setRenderTarget(target);
  new QuadMesh(material).render(renderer);
  const numbers = await renderer.readRenderTargetPixelsAsync(target, 0, 0, WIDE, HIGH);
  renderer.setRenderTarget(null);
  target.dispose();
  if (!(numbers instanceof Float32Array)) {
    throw new TypeError('the picture does not have the numbers asked for');
  }
  return numbers;
}

/** One of the four numbers of each point. */
function part(numbers: Float32Array, which: number): readonly number[] {
  return Array.from(
    { length: numbers.length / 4 },
    (_, point) => numbers[4 * point + which] ?? NaN,
  );
}

function mean(values: readonly number[]): number {
  return values.reduce((sum, own) => sum + own, 0) / values.length;
}

/** The share of the sky above that each cover hides, and how much sunlight comes to the ground on average. */
async function covers({ renderer, noise }: Bench): Promise<CloudView['covers']> {
  const field = new CloudField(noise);
  const light = new CloudLight(field);
  const place = screenUV.sub(0.5).mul(FIELD_M);
  const eye = vec3(place.x, 0, place.y);
  const seen = light.seen(eye, vec3(0, 1, 0), vec3(0), float(0.5), 64);
  const found: { name: string; covered: number; sunlight: number }[] = [];
  for (const name of CLOUD_NAMES) {
    field.show(renderer, name, [0, 1, 0]);
    const numbers = await numbersOf(renderer, vec4(seen.w, field.sunAt(eye), 0, 1));
    const covered = mean(part(numbers, 0).map((left) => (left < 0.5 ? 1 : 0)));
    found.push({ name, covered, sunlight: mean(part(numbers, 1)) });
  }
  return found;
}

/** On a map with the sun low: the share of places where the clouds seen toward the sun and the shadow agree. */
async function shadowsAgree({ renderer, noise }: Bench): Promise<number> {
  const field = new CloudField(noise);
  const light = new CloudLight(field);
  const sun = sunDirection(sunAt(15.5));
  field.show(renderer, 'scattered', sun);
  field.drift(CARRIED_M);
  const place = screenUV.sub(0.5).mul(8000);
  // From places as high as a hill, which the sun reaches from beside.
  const eye = vec3(place.x, 300, place.y);
  const seen = light.seen(eye, vec3(...sun), vec3(0), float(0.5), 64);
  const numbers = await numbersOf(renderer, vec4(seen.w, field.sunAt(eye), 0, 1));
  const [left, sunlight] = [part(numbers, 0), part(numbers, 1)];
  // Half the light straight through is 93% of all: Eq. (CLOUD-1).
  return mean(left.map((own, point) => (own < 0.5 === (sunlight[point] ?? NaN) < 0.928 ? 1 : 0)));
}

/** The brightest that clouds are, against a white sheet that faces the sun and the sky. */
async function brightness({ renderer, noise }: Bench, sky: ClearSky): Promise<readonly number[]> {
  const field = new CloudField(noise);
  const light = new CloudLight(field);
  const sun = sunDirection(sunAt(12));
  field.show(renderer, 'scattered', sun);
  light.show(sky, sun);
  // Up from the ground in all directions, as through a fisheye.
  const at = screenUV.sub(0.5).mul(2);
  const away = vec3(at.x, 0.5, at.y).normalize();
  const seen = light.seen(vec3(0), away, vec3(0), float(0.5), 64);
  const numbers = await numbersOf(renderer, seen);
  const sheet = (sky.sunKlx[1] + sky.skyKlx[1]) / Math.PI;
  const thick = part(numbers, 1).filter((_, point) => (numbers[4 * point + 3] ?? 1) < 0.02);
  const sorted = thick.map((own) => own / sheet).toSorted((one, other) => one - other);
  return [0.02, 0.5, 0.98].map((share) => sorted[Math.floor(share * sorted.length)] ?? NaN);
}

/** The most that clouds carried by the wind differ from the same clouds seen from as far the other way. */
async function carried({ renderer, noise }: Bench): Promise<number> {
  const field = new CloudField(noise);
  const light = new CloudLight(field);
  field.show(renderer, 'broken', [0, 1, 0]);
  const from = uniform(new Vector2());
  const at = screenUV.sub(0.5).mul(2);
  const eye = vec3(from.x, 0, from.y);
  const seen = light.seen(eye, vec3(at.x, 0.7, at.y).normalize(), vec3(0), float(0.5), 60);
  field.drift(CARRIED_M);
  const moved = part(await numbersOf(renderer, seen), 3);
  field.drift([0, 0]);
  const [north, east] = CARRIED_M;
  from.value.set(-east, north);
  const still = part(await numbersOf(renderer, seen), 3);
  return Math.max(...moved.map((own, point) => Math.abs(own - (still[point] ?? NaN))));
}

/** The clouds that `camera` sees, with very many steps. */
async function exactPicture(
  { renderer, noise }: Bench,
  sky: ClearSky,
  camera: PerspectiveCamera,
): Promise<Float32Array> {
  const sun = sunDirection(sunAt(15.5));
  const field = new CloudField(noise);
  const light = new CloudLight(field);
  field.show(renderer, 'scattered', sun);
  light.show(sky, sun);
  const [right, up, back] = [new Vector3(), new Vector3(), new Vector3()];
  camera.matrixWorld.extractBasis(right, up, back);
  const wide = 2 * Math.tan((camera.fov * Math.PI) / 360);
  const at = screenUV.sub(0.5).mul(vec2(wide, -wide));
  const away = vec3(...back.negate().toArray())
    .add(vec3(...right.toArray()).mul(at.x))
    .add(vec3(...up.toArray()).mul(at.y))
    .normalize();
  const eye = vec3(...camera.position.toArray());
  return numbersOf(renderer, light.seen(eye, away, vec3(0), float(0.5), FINE_STEPS));
}

/** How far each level's picture is from one with very many steps. */
async function quickPictures(bench: Bench, sky: ClearSky): Promise<readonly QuickPicture[]> {
  const { renderer } = bench;
  const camera = new PerspectiveCamera(60, 1, 0.1, 1000);
  camera.position.set(0, 2, 0);
  camera.lookAt(new Vector3(5, 5, -3));
  camera.updateMatrixWorld();
  const exact = await exactPicture(bench, sky, camera);
  const found: QuickPicture[] = [];
  for (const tier of TIERS) {
    const { clouds: quality } = qualityOf(tier);
    if (quality === undefined) {
      continue;
    }
    const clouds = new Clouds(renderer, quality, () => vec3(0));
    clouds.show('scattered', sky, sunDirection(sunAt(15.5)));
    for (let picture = 0; picture < (quality.isSteadied ? PICTURES : 1); picture += 1) {
      clouds.look(camera);
    }
    const quick = await numbersOf(renderer, clouds.picture);
    const off = (which: number): number =>
      mean(part(quick, which).map((own, i) => Math.abs(own - (exact[4 * i + which] ?? NaN))));
    found.push({ tier, left: off(3), light: off(1) / mean(part(exact, 1)) });
  }
  return found;
}

/** The least of the sky that shows through once clouds were there and are taken away. */
async function cleared({ renderer }: Bench, sky: ClearSky): Promise<number> {
  const { clouds: quality } = qualityOf('medium');
  if (quality === undefined) {
    throw new Error('the medium quality has no clouds');
  }
  const camera = new PerspectiveCamera(60, 1, 0.1, 1000);
  camera.lookAt(new Vector3(0, 5, -3));
  const clouds = new Clouds(renderer, quality, () => vec3(0));
  const sun = sunDirection(sunAt(12));
  clouds.show('broken', sky, sun);
  clouds.look(camera);
  clouds.show('none', sky, sun);
  clouds.look(camera);
  return Math.min(...part(await numbersOf(renderer, clouds.picture), 3));
}

async function run(): Promise<CloudView> {
  const query = new URLSearchParams(location.search);
  const canvas = document.querySelector('canvas');
  if (canvas === null) {
    throw new Error('no canvas');
  }
  const renderer = await startRenderer(canvas, {
    forceWebGl2: query.get('graphics') === 'webgl2',
    quality: qualityOf('medium'),
    timing: false,
  });
  renderer.setSize(4 * WIDE, 4 * HIGH, false);
  const bench = { renderer, noise: cloudNoise(renderer) };
  const sky = new ClearSky(new Air(), sunAt(12).altitudeDeg);
  return {
    covers: await covers(bench),
    shadowsAgree: await shadowsAgree(bench),
    brightness: await brightness(bench, sky),
    carried: await carried(bench),
    quick: await quickPictures(bench, sky),
    cleared: await cleared(bench, sky),
  };
}

const result = document.querySelector('#result');
run()
  .then((answer) => result?.replaceChildren(JSON.stringify(answer)))
  .catch((error: unknown) => result?.replaceChildren(JSON.stringify({ error: String(error) })));
