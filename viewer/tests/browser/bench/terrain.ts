/**
 * Draws the foothills from several heights, with the place of each point of the ground for its color, and
 * compares what the graphics card did with the heights that the engine has, for terrain.spec.ts (#62).
 *
 * `?quality=` chooses how finely, `?graphics=webgl2` how it is drawn. The answer is JSON in `#result`.
 */
import { positionWorld, vec4 } from 'three/tsl';
import {
  FloatType,
  Mesh,
  MeshBasicNodeMaterial,
  NearestFilter,
  PerspectiveCamera,
  RenderTarget,
  Scene,
  Vector3,
} from 'three/webgpu';
import type { WebGPURenderer } from 'three/webgpu';

import { loadEngine } from '../../../src/engine.ts';
import { daylightCalled } from '../../../src/light/presets.ts';
import { startRenderer } from '../../../src/outdoors.ts';
import { terrainAddresses } from '../../../src/physics/library.ts';
import { qualityOf, tierCalled } from '../../../src/quality/tiers.ts';
import { HILLS } from '../../../src/terrain/hills.ts';
import { Land } from '../../../src/terrain/land.ts';
import { MOVES_FROM } from '../../../src/terrain/levels.ts';
import { TerrainMesh } from '../../../src/terrain/mesh.ts';
import type { TerrainQuality } from '../../../src/terrain/mesh.ts';
import { HEIGHT, WIDTH } from './picture.ts';
import type { GroundView } from './results.ts';

/** The start of `scenarios/x500-hillside.toml`, on the terrain. */
const START_M = [3000, 4600] as const;
/** How high the camera is above the start, and how far down it looks. It looks west, to the mountains. */
const EYES = [
  { eyeM: 2, down: 0.02 },
  { eyeM: 40, down: 0.1 },
  { eyeM: 400, down: 0.3 },
  { eyeM: 3000, down: 0.8 },
] as const;
const FOV_DEG = 45;
/** Points of a picture 1080 high for a small angle in radians. */
const POINTS_PER_RAD = 1080 / 2 / Math.tan((FOV_DEG * Math.PI) / 360);

interface Bench {
  readonly renderer: WebGPURenderer;
  readonly scene: Scene;
  readonly terrain: TerrainMesh;
  readonly land: Land;
  readonly quality: TerrainQuality;
}

/** East, up and south of the start for each point, and 1 if there is ground, in rows from below. */
async function placesFrom(
  { renderer, scene, terrain }: Bench,
  camera: PerspectiveCamera,
): Promise<Float32Array> {
  const target = new RenderTarget(WIDTH, HEIGHT, {
    type: FloatType,
    minFilter: NearestFilter,
    magFilter: NearestFilter,
  });
  terrain.look(camera);
  renderer.setRenderTarget(target);
  renderer.render(scene, camera);
  const values = await renderer.readRenderTargetPixelsAsync(target, 0, 0, WIDTH, HEIGHT);
  if (!(values instanceof Float32Array)) {
    throw new TypeError('the picture does not have the numbers asked for');
  }
  if ('isWebGLBackend' in renderer.backend) {
    return values;
  }
  const rows = Array.from({ length: HEIGHT }, (_, row) => HEIGHT - 1 - row);
  const upright = new Float32Array(values.length);
  for (const [to, from] of rows.entries()) {
    upright.set(values.subarray(4 * WIDTH * from, 4 * WIDTH * (from + 1)), 4 * WIDTH * to);
  }
  return upright;
}

/** Points without ground below one that has some. */
function holesIn(places: Float32Array): number {
  const isGround = (row: number, column: number): boolean =>
    places[4 * (row * WIDTH + column) + 3] === 1;
  const columns = Array.from({ length: WIDTH }, (_, column) => column);
  const inColumn = (column: number): number => {
    const rows = Array.from({ length: HEIGHT }, (_, row) => row);
    const highest = rows.findLast((row) => isGround(row, column)) ?? 0;
    return rows.filter((row) => row < highest && !isGround(row, column)).length;
  };
  return columns.reduce((sum, column) => sum + inColumn(column), 0);
}

/** Whether a place is on the map: beyond it the engine has no ground. */
function isMapped({ landscape }: Land, northM: number, eastM: number): boolean {
  const { southwest, spacingM, points } = landscape;
  const [up, right] = [(northM - southwest[0]) / spacingM, (eastM - southwest[1]) / spacingM];
  return up > 0 && right > 0 && up < points[0] - 1 && right < points[1] - 1;
}

/** The points of the picture that show the map: where they are, and how far from the engine's ground. */
function mapped(land: Land, places: Float32Array): readonly (readonly [Vector3, number])[] {
  return Array.from({ length: places.length / 4 }, (_, point) =>
    places.subarray(4 * point, 4 * point + 4),
  )
    .filter(([east = 0, , south = 0, ground]) => ground === 1 && isMapped(land, -south, east))
    .map(([east = 0, up = 0, south = 0]) => [
      new Vector3(east, up, south),
      Math.abs(up - land.heightM(-south, east)),
    ]);
}

/** How far the drawn ground is from the engine's, in the picture from `eye`. */
function compared(
  { land, quality }: Bench,
  eye: Vector3,
  places: Float32Array,
): Omit<GroundView, 'eyeM' | 'holes'> {
  const aboveM = Math.abs(eye.y - land.heightM(-eye.z, eye.x));
  const levels = Array.from({ length: 12 }, () => ({ errorM: 0, points: 0 }));
  const seen = mapped(land, places);
  let nearM = 0;
  for (const [place, errorM] of seen) {
    const awayM = Math.hypot(place.x - eye.x, place.z - eye.z, aboveM);
    const reaches = awayM / land.landscape.spacingM / quality.reach;
    nearM = reaches < MOVES_FROM ? Math.max(nearM, errorM) : nearM;
    const level = levels[Math.max(Math.ceil(Math.log2(reaches)), 0)];
    if (level !== undefined) {
      level.errorM = Math.max(level.errorM, errorM);
      level.points = Math.max(level.points, (errorM / eye.distanceTo(place)) * POINTS_PER_RAD);
    }
  }
  return { points: seen.length, nearM, levels };
}

async function viewFrom(
  bench: Bench,
  { eyeM, down }: { readonly eyeM: number; readonly down: number },
): Promise<GroundView> {
  const camera = new PerspectiveCamera(FOV_DEG, WIDTH / HEIGHT, 0.05, 60_000);
  camera.position.set(0, eyeM, 0);
  camera.lookAt(new Vector3(-1, eyeM - down, -0.2));
  const places = await placesFrom(bench, camera);
  return { eyeM, holes: holesIn(places), ...compared(bench, camera.position, places) };
}

async function run(): Promise<readonly GroundView[]> {
  const query = new URLSearchParams(location.search);
  const canvas = document.querySelector('canvas');
  if (canvas === null) {
    throw new Error('no canvas');
  }
  const quality = qualityOf(tierCalled(query.get('quality') ?? ''));
  const renderer = await startRenderer(canvas, daylightCalled('noon'), {
    forceWebGl2: query.get('graphics') === 'webgl2',
    quality,
    timing: false,
  });
  renderer.setClearColor(0, 0);
  const file = await fetch(terrainAddresses()[HILLS.file] ?? '');
  const engine = await loadEngine();
  const land = new Land(engine.landscape(new Uint8Array(await file.arrayBuffer()), START_M));
  const { terrain: fineness } = quality.ground;
  const terrain = new TerrainMesh(land, fineness);
  const material = new MeshBasicNodeMaterial();
  material.positionNode = terrain.position;
  // Not a color, which could not be negative.
  material.fragmentNode = vec4(positionWorld, 1);
  const mesh = new Mesh(terrain.geometry, material);
  mesh.frustumCulled = false;
  const scene = new Scene();
  scene.add(mesh);
  const views: GroundView[] = [];
  for (const eye of EYES) {
    views.push(await viewFrom({ renderer, scene, terrain, land, quality: fineness }, eye));
  }
  return views;
}

const result = document.querySelector('#result');
run()
  .then((answer) => result?.replaceChildren(JSON.stringify(answer)))
  .catch((error: unknown) => result?.replaceChildren(JSON.stringify({ error: String(error) })));
