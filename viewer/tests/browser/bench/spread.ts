/** Draws bright lines that move or are out of focus, for spread.spec.ts (#66). */
import { Color, Mesh, MeshBasicNodeMaterial, PlaneGeometry, Scene } from 'three/webgpu';
import type { WebGPURenderer } from 'three/webgpu';

import { SHARP } from '../../../src/picture/taken.ts';
import type { SpreadSeen } from './results.ts';
import { AWAY_M, HEIGHT, HISTORY, POINT_M, SETTLED, WIDTH, drawn, started } from './still.ts';

/** How wide the lines are, in points. */
const LINE = 8;
/** How far one moves with each picture, in points, and for how much of that time the shutter is open. */
const MOVES = 20;
const OPEN = 0.6;
/** What is sharp is this far away, and what is infinitely far away is this share of the picture wide. */
const FOCUS_M = 2;
const FAR_BLUR = 0.06;

/** A wall of one brightness, `points` wide in the picture and `awayM` from the camera. */
function strip(points: number, light: number, awayM: number): Mesh {
  const larger = awayM / AWAY_M;
  const material = new MeshBasicNodeMaterial({ color: new Color(light, light, light) });
  const wide = points * POINT_M * larger;
  const mesh = new Mesh(new PlaneGeometry(wide, 4 * larger), material);
  mesh.position.z = AWAY_M - awayM;
  return mesh;
}

/** The mean light of each column of points, from the left. The rows by the edges are left out. */
function columns(light: Float64Array): readonly number[] {
  const rows = Array.from({ length: HEIGHT / 2 }, (_, row) => row + HEIGHT / 4);
  return Array.from({ length: WIDTH }, (_, column) =>
    rows.reduce((sum, row) => sum + (light[row * WIDTH + column] ?? 0) / rows.length, 0),
  );
}

function total(values: readonly number[]): number {
  return values.reduce((sum, value) => sum + value, 0);
}

/** How much of the column whose middle is `at` lies between `from` and `to`. */
function overlap(at: number, from: number, to: number): number {
  return Math.max(0, Math.min(at + 0.5, to) - Math.max(at - 0.5, from));
}

/** A line of width `LINE` about `middle`, smeared evenly over `way`, as columns of light. */
function smeared(middle: number, way: number): readonly number[] {
  const steps = 200;
  return Array.from({ length: WIDTH }, (_, column) =>
    total(
      Array.from({ length: steps }, (__, step) => {
        const at = middle + ((step + 0.5) / steps - 0.5) * way;
        return overlap(column + 0.5, at - LINE / 2, at + LINE / 2) / steps;
      }),
    ),
  );
}

/** A bright line that crosses the picture in front of a dark wall. */
async function motionOf(renderer: WebGPURenderer): Promise<SpreadSeen['motion']> {
  const scene = new Scene();
  const line = strip(LINE, 1, AWAY_M);
  scene.add(line, strip(4 * WIDTH, 0, 2 * AWAY_M));
  const middle = (picture: number): number => (picture + 10 - SETTLED) * MOVES;
  const move = (picture: number): void => {
    line.position.x = middle(picture) * POINT_M;
  };
  const taken = { ...SHARP, motionShare: OPEN };
  const effects = { ...HISTORY, motionSamples: 12 };
  const seen = columns(await drawn(renderer, { scene, effects, move, taken }));
  const plain = columns(await drawn(renderer, { scene, effects: HISTORY, move }));
  const exact = smeared(WIDTH / 2 + middle(SETTLED - 1), OPEN * MOVES);
  const off = exact.map((value, column) => Math.abs(value - (seen[column] ?? 0)));
  return { off: total(off) / total(exact), total: total(seen) / total(plain) };
}

/** What a dark, still strip gets of the light of a wall of lines that moves behind it. */
async function leakOf(renderer: WebGPURenderer): Promise<number> {
  const scene = new Scene();
  const lines = Array.from({ length: 80 }, (_, index) => {
    const line = strip(LINE, 1, 1.5 * AWAY_M);
    line.position.x = (index - 60) * 3 * LINE * POINT_M;
    return line;
  });
  scene.add(strip(60, 0, AWAY_M), ...lines);
  const starts = lines.map(({ position }) => position.x);
  const move = (picture: number): void => {
    for (const [index, line] of lines.entries()) {
      line.position.x = (starts[index] ?? 0) + picture * MOVES * POINT_M * 0.3;
    }
  };
  const taken = { ...SHARP, motionShare: OPEN };
  const effects = { ...HISTORY, motionSamples: 12 };
  const seen = columns(await drawn(renderer, { scene, effects, move, taken }));
  const behind = seen.slice(WIDTH / 2 - 28, WIDTH / 2 + 28);
  return total(behind) / behind.length;
}

/** The radius of the disk that a line `awayM` away is made of. */
async function focusOf(
  renderer: WebGPURenderer,
  awayM: number,
): Promise<SpreadSeen['focus'][number]> {
  const scene = new Scene();
  scene.add(strip(LINE, 1, awayM), strip(4 * WIDTH, 0, 8));
  const taken = { ...SHARP, focusM: FOCUS_M, farBlur: FAR_BLUR };
  const effects = { ...HISTORY, focusSamples: 64 };
  const seen = columns(await drawn(renderer, { scene, effects, taken }));
  const plain = columns(await drawn(renderer, { scene, effects: HISTORY }));
  const spreadOf = (light: readonly number[]): number =>
    total(light.map((value, column) => value * (column + 0.5 - WIDTH / 2) ** 2)) / total(light);
  // The light of a disk of radius r is r / 2 from its middle in the mean of squares.
  const radius = 2 * Math.sqrt(Math.max(spreadOf(seen) - spreadOf(plain), 0));
  const expected = (Math.abs(awayM - FOCUS_M) / awayM) * (FAR_BLUR / 2) * HEIGHT;
  return { awayM, radius, expected, total: total(seen) / total(plain) };
}

async function sharpOf(renderer: WebGPURenderer): Promise<number> {
  const scene = new Scene();
  scene.add(strip(LINE, 1, FOCUS_M), strip(4 * WIDTH, 0, 8));
  const taken = { ...SHARP, focusM: FOCUS_M, farBlur: FAR_BLUR };
  const effects = { ...HISTORY, focusSamples: 64 };
  const seen = columns(await drawn(renderer, { scene, effects, taken }));
  const inside = seen.slice((WIDTH - LINE) / 2 + 1, (WIDTH + LINE) / 2 - 1);
  return 1 - total(inside) / inside.length;
}

async function run(): Promise<SpreadSeen> {
  const query = new URLSearchParams(location.search);
  const renderer = await started(query.get('graphics') !== 'webgpu');
  // WebGPU without a graphics card takes a minute for all of them. What differs there shows at one, too.
  const distances = query.get('graphics') === 'webgpu' ? [5] : [1.4, 1.7, 2.6, 5];
  const focus = [];
  for (const awayM of distances) {
    focus.push(await focusOf(renderer, awayM));
  }
  return {
    motion: await motionOf(renderer),
    leaked: await leakOf(renderer),
    focus,
    sharp: await sharpOf(renderer),
  };
}

const result = document.querySelector('#result');
run()
  .then((answer) => result?.replaceChildren(JSON.stringify(answer)))
  .catch((error: unknown) => result?.replaceChildren(JSON.stringify({ error: String(error) })));
