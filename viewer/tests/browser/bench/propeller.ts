/**
 * Looks along the axis of a turning propeller and measures how opaque it is (#37).
 *
 * Each picture is taken in front of black and of gray. What the gray adds is what the propeller lets
 * through, whatever its own color and light.
 */
import { Color, LinearToneMapping, OrthographicCamera, Scene } from 'three/webgpu';
import type { WebGPURenderer } from 'three/webgpu';

import { buildPropellers } from '../../../src/airframe/propeller.ts';
import type { PropellerShape, Spin } from '../../../src/airframe/shape.ts';
import { HEIGHT, WIDTH, luminances } from './picture.ts';
import type { BlurPoint, BlurSteps, BlurView, BlurViews } from './results.ts';

/** Half the height of the picture, over the tip radius. */
const HALF_HEIGHT = 1.05;
const BLACK = new Color(0, 0, 0);
const GRAY = new Color(0.9, 0.9, 0.9);

const RADII = [0.22, 0.35, 0.5, 0.65, 0.8, 0.95];
const DIRECTIONS = 24;

/** Angles swept while the shutter is open: blades, three smears, and disks. */
const SWEEPS = [0.02, 0.6, 1.7, 3, Math.PI, 5.2];
const TURNED_RAD = 0.7;
const OPEN_S = 0.001;
const ROLLED_RAD = 2.5;

/** The rise of the speed from one step to the next, as the angle swept. */
const STEP_RAD = 0.02;
const LAST_SWEEP_RAD = 3.6;

/** A propeller alone, seen from above. */
interface Stage {
  readonly look: (turnedRad: number, sweepRad: number, readoutRad: number) => Promise<Float64Array>;
}

async function stage(renderer: WebGPURenderer, shape: PropellerShape, spin: Spin): Promise<Stage> {
  const one = { ...shape, rotors: [{ index: 0, hub: [0, 0, 0], axis: [0, 0, -1], spin }] } as const;
  const propellers = buildPropellers(one, BLACK);
  const scene = new Scene();
  scene.add(...propellers.meshes);
  const high = HALF_HEIGHT * shape.radiusM;
  const wide = (high * WIDTH) / HEIGHT;
  const camera = new OrthographicCamera(-wide, wide, high, -high, 0.1, 2);
  camera.position.set(0, 1, 0);
  camera.up.set(0, 0, -1);
  camera.lookAt(0, 0, 0);
  const behind = async (color: Color): Promise<Float64Array> => {
    scene.background = color;
    await new Promise(requestAnimationFrame);
    renderer.render(scene, camera);
    return luminances(renderer.domElement);
  };
  const plain = await behind(GRAY);
  const [empty = 1] = plain;
  return {
    look: async (turnedRad, sweepRad, readoutRad): Promise<Float64Array> => {
      const speedRadS = sweepRad / OPEN_S;
      const shutter = { openS: OPEN_S, readoutS: readoutRad / speedRadS };
      propellers.turn([{ angleRad: turnedRad, speedRadS }], shutter);
      const [black, gray] = [await behind(BLACK), await behind(GRAY)];
      return gray.map((value, point) => 1 - (value - (black[point] ?? 0)) / empty);
    },
  };
}

/** The point of the picture nearest to `ratio` of the tip radius in a direction. */
function pointAt(
  opacity: Float64Array,
  { radiusM }: PropellerShape,
  ratio: number,
  direction: number,
  spin: Spin,
): BlurPoint {
  const scale = HEIGHT / (2 * HALF_HEIGHT);
  const column = Math.floor(WIDTH / 2 + ratio * scale * Math.cos(direction));
  const row = Math.floor(HEIGHT / 2 - ratio * scale * Math.sin(direction));
  const right = (column + 0.5 - WIDTH / 2) / scale;
  const up = (HEIGHT / 2 - row - 0.5) / scale;
  return {
    atM: Math.hypot(right, up) * radiusM,
    angleRad: Math.atan2(up, right) * (spin === 'ccw' ? 1 : -1),
    row: (row + 0.5) / HEIGHT,
    opacity: opacity[row * WIDTH + column] ?? Number.NaN,
  };
}

function prepare(renderer: WebGPURenderer): void {
  // Black propellers in plain numbers: what is measured is what they let through.
  Object.assign(renderer, { toneMapping: LinearToneMapping, toneMappingExposure: 1 });
}

/** The propeller at several speeds, both ways around, and read row by row. */
export async function blurViews(
  renderer: WebGPURenderer,
  propeller: PropellerShape,
): Promise<BlurViews> {
  prepare(renderer);
  const views: BlurView[] = [];
  for (const spin of ['ccw', 'cw'] as const) {
    const { look } = await stage(renderer, propeller, spin);
    const cases = [...SWEEPS.map((sweep) => [sweep, 0] as const), [0.6, ROLLED_RAD] as const];
    for (const [sweepRad, readoutRad] of cases) {
      const opacity = await look(TURNED_RAD, sweepRad, readoutRad);
      const points = RADII.flatMap((ratio) =>
        Array.from({ length: DIRECTIONS }, (_, index) =>
          pointAt(opacity, propeller, ratio, (2 * Math.PI * (index + 0.3)) / DIRECTIONS, spin),
        ),
      );
      views.push({ spin, turnedRad: TURNED_RAD, sweepRad, readoutRad, points });
    }
  }
  return { propeller, views };
}

/** The propeller at one angle while its speed rises from almost nothing past the blade spacing. */
export async function blurSteps(
  renderer: WebGPURenderer,
  propeller: PropellerShape,
): Promise<BlurSteps> {
  prepare(renderer);
  const { look } = await stage(renderer, propeller, 'ccw');
  const steps: BlurSteps['steps'][number][] = [];
  let before = await look(TURNED_RAD, STEP_RAD, 0);
  for (let sweepRad = 2 * STEP_RAD; sweepRad < LAST_SWEEP_RAD; sweepRad += STEP_RAD) {
    const now = await look(TURNED_RAD, sweepRad, 0);
    const changes = now.map((value, point) => Math.abs(value - (before[point] ?? 0)));
    steps.push({
      sweepRad,
      most: changes.reduce((most, change) => Math.max(most, change), 0),
      mean: now.reduce((sum, value) => sum + value, 0) / now.length,
    });
    before = now;
  }
  return { propeller, steps };
}
