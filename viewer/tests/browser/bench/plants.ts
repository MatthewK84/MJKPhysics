/**
 * Draws the air near the ground as numbers, and grass, shrubs and trees while a gust passes, for plants.spec.ts (#63).
 *
 * `?quality=` chooses how much grass, `?graphics=webgl2` how it is drawn. The answer is JSON in `#result`.
 */
import { float, positionWorld, screenUV, vec2, vec4 } from 'three/tsl';
import {
  Color,
  FloatType,
  Mesh,
  MeshBasicNodeMaterial,
  NearestFilter,
  PerspectiveCamera,
  PlaneGeometry,
  RenderTarget,
  Scene,
  Vector3,
} from 'three/webgpu';
import type { Node, WebGPURenderer } from 'three/webgpu';

import { washOf } from '../../../src/downwash/wash.ts';
import { Ground } from '../../../src/ground/ground.ts';
import type { GroundColors } from '../../../src/ground/surface.ts';
import { startRenderer } from '../../../src/outdoors.ts';
import { FlowNodes } from '../../../src/plants/flow-nodes.ts';
import { NO_WASH } from '../../../src/downwash/wash.ts';
import { airAt, flowOf } from '../../../src/plants/flow.ts';
import type { Flow, Wind } from '../../../src/plants/flow.ts';
import { Grass } from '../../../src/plants/grass.ts';
import { patchReader } from '../../../src/ground/noise.ts';
import { coverOf } from '../../../src/ground/surface.ts';
import { unevenAt } from '../../../src/ground/sampling.ts';
import { woodsAt } from '../../../src/plants/woods.ts';
import { drawn } from '../../../src/plants/trees.ts';
import type { Plant, PlantKind } from '../../../src/plants/woods.ts';
import { qualityOf, tierCalled } from '../../../src/quality/tiers.ts';
import type { Quality } from '../../../src/quality/tiers.ts';
import { clearing } from '../../../src/terrain/land.ts';
import { HEIGHT, WIDTH } from './picture.ts';
import type { GustPassed, Leaning, PlantView } from './results.ts';

/** The aircraft hovers here, north and east of the start. */
const AIRCRAFT = [30, -20] as const;
/** The map of the air is as wide as this, in meters, with the aircraft in its middle. */
const MAP_M = { east: 60, north: 40 } as const;
/** Steady wind to the east, and a gust that takes 4 s to pass. */
const WIND: Wind = {
  steadyMS: [0, 2],
  gusts: [{ startS: 10, peakMS: [0, 7], lengthM: 4, falls: true }],
};
const PEAK_S = 12;
/** The grass is watched this far downwind of the aircraft, from this high up. */
const PLACES_M = [-6, 0, 6] as const;
const EYE_M = 1.5;
/** From one picture to the next, and how many before and after the peak at a place. */
const STEP_S = 0.25;
const STEPS = 12;
/** Plants in a row, each of which swings in its own time. */
const ROW = 9;
/** The woods are compared on a square this wide, on a hillside that rises so much for each meter. */
const WOODS_M = 2000;
const HILLSIDE = 0.2;
const PLAIN = new Color(1, 1, 1);

interface Bench {
  readonly renderer: WebGPURenderer;
  readonly ground: Ground;
  readonly quality: Quality;
}

/** The numbers that `scene` has for colors, seen from `camera`. */
async function numbersOf(
  renderer: WebGPURenderer,
  scene: Scene,
  camera: PerspectiveCamera,
): Promise<Float32Array> {
  const target = new RenderTarget(WIDTH, HEIGHT, {
    type: FloatType,
    minFilter: NearestFilter,
    magFilter: NearestFilter,
  });
  renderer.setRenderTarget(target);
  renderer.render(scene, camera);
  const values = await renderer.readRenderTargetPixelsAsync(target, 0, 0, WIDTH, HEIGHT);
  target.dispose();
  if (!(values instanceof Float32Array)) {
    throw new TypeError('the picture does not have the numbers asked for');
  }
  return values;
}

/** The air at `timeS`, with or without the wash of an aircraft of 2 kg that hovers 1.5 m up. */
function flowAt(timeS: number, hasWash: boolean): Flow {
  const hovering = {
    at: AIRCRAFT,
    heightM: 1.5,
    pushN: 19.6,
    areaM2: 0.2,
    pastMS: [0, 2],
  } as const;
  const crossedM = [Math.max(timeS - 10, 0) * 2];
  return flowOf(WIND, { timeS, at: AIRCRAFT, crossedM }, hasWash ? washOf(hovering) : NO_WASH);
}

/** The most that the air on the graphics card differs from `airAt` on the map, and the fastest there. */
async function airOnMap({ renderer, ground }: Bench, timeS: number): Promise<readonly number[]> {
  const flow = new FlowNodes(ground.photos, 0);
  const now = flowAt(timeS, true);
  flow.show(now);
  const across = screenUV.sub(0.5).mul(vec2(MAP_M.east, -MAP_M.north));
  const place = across.add(vec2(AIRCRAFT[1], AIRCRAFT[0]));
  const material = new MeshBasicNodeMaterial();
  material.vertexNode = vec4(vec2(positionWorld.x, positionWorld.y), 0, 1);
  // Not a color, which could not be negative.
  material.fragmentNode = vec4(flow.at(place), place);
  const scene = new Scene();
  const map = new Mesh(new PlaneGeometry(2, 2), material);
  map.frustumCulled = false;
  scene.add(map);
  const numbers = await numbersOf(renderer, scene, new PerspectiveCamera());
  const off = Array.from({ length: numbers.length / 4 }, (_, point) => {
    const [east = 0, north = 0, atEast = 0, atNorth = 0] = numbers.subarray(4 * point);
    const [toNorth, toEast] = airAt(now, [atNorth, atEast]);
    return [Math.hypot(east - toEast, north - toNorth), Math.hypot(toNorth, toEast)] as const;
  });
  return [0, 1].map((which) => off.reduce((most, pair) => Math.max(most, pair[which] ?? 0), 0));
}

/** The most that the woods painted on a hillside differ from those that trees grow in, from 0 to 1. */
async function woodsOnMap({ renderer, ground }: Bench): Promise<readonly number[]> {
  const place = screenUV.sub(0.5).mul(vec2(WOODS_M, -WOODS_M));
  const patchy = (sizeM: number): Node<'float'> => unevenAt(ground.photos, sizeM, place);
  const rise = vec2(0, HILLSIDE);
  const material = new MeshBasicNodeMaterial();
  material.vertexNode = vec4(vec2(positionWorld.x, positionWorld.y), 0, 1);
  material.fragmentNode = vec4(coverOf(patchy, { rise, paving: float(0), place }).forest, place, 1);
  const scene = new Scene();
  const map = new Mesh(new PlaneGeometry(2, 2), material);
  map.frustumCulled = false;
  scene.add(map);
  const numbers = await numbersOf(renderer, scene, new PerspectiveCamera());
  const hillside = {
    heightM: (northM: number): number => northM * HILLSIDE,
    patchAt: patchReader(),
    isPaved: false,
  };
  const pairs = Array.from({ length: numbers.length / 4 }, (_, point) => {
    const [painted = 0, atEast = 0, atNorth = 0] = numbers.subarray(4 * point);
    return [painted, woodsAt(hillside, atNorth, atEast).woods] as const;
  });
  const worst = pairs.reduce((most, [one, other]) => Math.max(most, Math.abs(one - other)), 0);
  return [worst, pairs.reduce((sum, [one]) => sum + one, 0) / pairs.length];
}

/** The height that one in twenty points on the blades is above, seen from over them, in meters. */
function tipHeight(numbers: Float32Array): number {
  const heights = Array.from({ length: numbers.length / 4 }, (_, point) => point * 4)
    .filter((point) => numbers[point + 3] === 1)
    .map((point) => numbers[point + 1] ?? 0)
    .toSorted((one, other) => one - other);
  return heights[Math.floor(heights.length * 0.95)] ?? Number.NaN;
}

/** The middle of the time in which `values` are not what they are before and after, in steps from the peak. */
function middleOf(values: readonly number[]): number {
  const before = ((values[0] ?? 0) + (values.at(-1) ?? 0)) / 2;
  const total = values.reduce((sum, own) => sum + own - before, 0);
  return values.reduce((sum, own, index) => sum + (own - before) * (index - STEPS), 0) / total;
}

/** The grass `beyondM` downwind of the aircraft while the gust passes. */
async function gustAt({ renderer, ground, quality }: Bench, beyondM: number): Promise<GustPassed> {
  const flow = new FlowNodes(ground.photos);
  if (quality.grass === undefined) {
    throw new RangeError('no grass at this quality');
  }
  const grass = new Grass(ground, flow, new Color(1, 1, 1), quality.grass);
  const material = new MeshBasicNodeMaterial({ side: 2 });
  material.positionNode = grass.position;
  material.fragmentNode = vec4(positionWorld, float(1));
  grass.mesh.material = material;
  const camera = new PerspectiveCamera(45, WIDTH / HEIGHT, 0.05, 100);
  const [north, east] = [AIRCRAFT[0], AIRCRAFT[1] + beyondM];
  camera.position.set(east, EYE_M, -north);
  camera.lookAt(new Vector3(east, 0, -north - 0.01));
  grass.look(camera);
  const scene = new Scene();
  scene.add(grass.mesh);
  const arrivesS = PEAK_S + beyondM / 2;
  const heights: number[] = [];
  for (let step = -STEPS; step <= STEPS; step += 1) {
    flow.show(flowAt(arrivesS + step * STEP_S, false));
    heights.push(tipHeight(await numbersOf(renderer, scene, camera)));
  }
  const beforeM = ((heights[0] ?? 0) + (heights.at(-1) ?? 0)) / 2;
  return {
    beyondM,
    middleS: arrivesS + middleOf(heights) * STEP_S,
    beforeM,
    lowestM: Math.min(...heights),
  };
}

/** Plants of one kind and height in a row across the wind, so that a gust comes to all of them at once. */
function rowOf(kind: PlantKind, heightM: number): readonly Plant[] {
  return Array.from({ length: ROW }, (_, index) => ({
    kind,
    northM: AIRCRAFT[0] + (index - (ROW - 1) / 2) * heightM,
    eastM: AIRCRAFT[1],
    groundM: 0,
    heightM,
    turnRad: index,
  }));
}

/** How far downwind the tops of the plants lean, in parts of their height: the mean of the highest points. */
function leanOf(numbers: Float32Array, heightM: number): number {
  const tops = Array.from({ length: numbers.length / 4 }, (_, point) => point * 4)
    .filter((point) => numbers[point + 3] === 1 && (numbers[point + 1] ?? 0) > 0.8 * heightM)
    .map((point) => ((numbers[point] ?? 0) - AIRCRAFT[1]) / heightM);
  return tops.reduce((sum, own) => sum + own, 0) / tops.length;
}

/** How plants lean while the gust passes, drawn whole and as flat pictures. */
async function leansOf(bench: Bench, kind: PlantKind, heightM: number): Promise<Leaning> {
  const { renderer, ground } = bench;
  const flow = new FlowNodes(ground.photos, 0);
  const colors = { pine: PLAIN, shrub: PLAIN, bark: PLAIN };
  const lean = async (way: 'whole' | 'flat'): Promise<readonly number[]> => {
    // Whole ones up to very far, or flat ones from very close by.
    const quality = { wholeM: way === 'whole' ? 1e6 : 1e-3, reachM: 1e6 };
    const plants = drawn(renderer, flow, kind, colors, quality)[way];
    plants.show(rowOf(kind, heightM));
    const { mesh } = plants;
    mesh.material.fragmentNode = vec4(positionWorld, float(1));
    // From the south, across the wind, and high enough to see every top in the row.
    const camera = new PerspectiveCamera(20, WIDTH / HEIGHT, 0.1, 1000);
    const [north, east] = AIRCRAFT;
    camera.position.set(east, 9 * heightM, -north + 15 * heightM);
    camera.lookAt(new Vector3(east, heightM * 0.8, -north));
    const scene = new Scene();
    scene.add(mesh);
    const leans: number[] = [];
    for (let step = -STEPS; step <= STEPS; step += 1) {
      flow.show(flowAt(PEAK_S + step * STEP_S, false));
      leans.push(leanOf(await numbersOf(renderer, scene, camera), heightM));
    }
    return leans;
  };
  const [whole, flat] = [await lean('whole'), await lean('flat')];
  return { kind, middleS: PEAK_S + middleOf(whole) * STEP_S, whole, flat };
}

function groundColors(): GroundColors {
  const plain = PLAIN;
  return {
    grass: plain,
    soil: plain,
    forest: plain,
    rock: plain,
    concrete: plain,
    asphalt: plain,
    paint: plain,
  };
}

async function run(): Promise<PlantView> {
  const query = new URLSearchParams(location.search);
  const canvas = document.querySelector('canvas');
  if (canvas === null) {
    throw new Error('no canvas');
  }
  const quality = qualityOf(tierCalled(query.get('quality') ?? ''));
  const renderer = await startRenderer(canvas, {
    forceWebGl2: query.get('graphics') === 'webgl2',
    quality,
    timing: false,
  });
  renderer.setClearColor(0, 0);
  const ground = new Ground(groundColors(), quality.ground);
  ground.show(clearing({ north: 0, east: 0 }), false);
  const bench = { renderer, ground, quality };
  const maps: (readonly number[])[] = [];
  for (const timeS of [5, 9, 11.3, 13]) {
    maps.push(await airOnMap(bench, timeS));
  }
  const gust: GustPassed[] = [];
  for (const beyondM of PLACES_M) {
    gust.push(await gustAt(bench, beyondM));
  }
  return {
    airErrorsMS: maps.map(([error = Number.NaN]) => error),
    fastestMS: Math.max(...maps.map(([, fastest = 0]) => fastest)),
    gust,
    woods: await woodsOnMap(bench),
    leaning: [await leansOf(bench, 'shrub', 1.2), await leansOf(bench, 'pine', 9)],
  };
}

const result = document.querySelector('#result');
run()
  .then((answer) => result?.replaceChildren(JSON.stringify(answer)))
  .catch((error: unknown) => result?.replaceChildren(JSON.stringify({ error: String(error) })));
