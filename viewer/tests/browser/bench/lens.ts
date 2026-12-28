/** Measures where a lens puts things in the picture, and how it darkens the edge (#38). */
import {
  AgXToneMapping,
  Color,
  LinearToneMapping,
  Mesh,
  MeshBasicNodeMaterial,
  PerspectiveCamera,
  Scene,
  SphereGeometry,
} from 'three/webgpu';
import type { WebGPURenderer } from 'three/webgpu';

import { PicturePipeline } from '../../../src/picture/pipeline.ts';
import { HEIGHT, WIDTH, levels, luminances } from './picture.ts';
import type { LensPoint, LensView, LensViews } from './results.ts';
import { PLAIN } from './still.ts';

const ANGLES_DEG = [10, 25, 40, 50, 58];
const DIRECTIONS_DEG = [0, 30, 160, 205, 340];
const BALL_DEG = 0.7;
/** From an ordinary lens to a fisheye, each with the angle it sees from bottom to top. */
const LENSES = [
  { bend: 0, fovDeg: 90 },
  { bend: 0.5, fovDeg: 80 },
  { bend: 1, fovDeg: 80 },
];
/** A difference of more levels than this, of 255, can be seen. */
const SEEN = 5;
/** The least that makes the scene's picture a step of its own. */
const LEAST_BEND = 0.0001;
const DEG = Math.PI / 180;
const FAR_M = 10;

/** Draws a scene through a lens. */
type Draw = (lens: Lens) => Promise<void>;

interface Lens {
  readonly bend: number;
  readonly fovDeg: number;
}

/** A dark or bright room to put things in, and how to draw it. */
interface Room {
  readonly scene: Scene;
  readonly draw: Draw;
}

/** The lens alone, with smooth edges and nothing else. */
const LENS_ONLY = { ...PLAIN, edges: 'samples' } as const;

function drawingOf(
  renderer: WebGPURenderer,
  scene: Scene,
  camera: PerspectiveCamera,
  look: () => void,
): Draw {
  const picture = new PicturePipeline(renderer, scene, camera, LENS_ONLY);
  return async (lens): Promise<void> => {
    await new Promise(requestAnimationFrame);
    const seen = camera.fov;
    const see = (fovDeg: number): void => {
      Object.assign(camera, { fov: fovDeg });
      camera.updateProjectionMatrix();
      look();
    };
    picture.render(lens, see);
    see(seen);
  };
}

function roomOf(renderer: WebGPURenderer): Room {
  const scene = new Scene();
  const camera = new PerspectiveCamera(45, WIDTH / HEIGHT, 0.1, 100);
  return { scene, draw: drawingOf(renderer, scene, camera, () => undefined) };
}

function ballAt(angleDeg: number, directionDeg: number): Mesh {
  const ball = new Mesh(
    new SphereGeometry(FAR_M * BALL_DEG * DEG, 24, 16),
    new MeshBasicNodeMaterial({ color: new Color(1, 1, 1) }),
  );
  const across = FAR_M * Math.sin(angleDeg * DEG);
  ball.position.set(
    across * Math.cos(directionDeg * DEG),
    across * Math.sin(directionDeg * DEG),
    -FAR_M * Math.cos(angleDeg * DEG),
  );
  return ball;
}

/** The middle of what shines in a picture, in points from the picture's. */
function middleOf(light: Float64Array): { readonly right: number; readonly up: number } {
  const total = light.reduce((sum, value) => sum + value, 0);
  const mean = (place: (point: number) => number): number =>
    light.reduce((sum, value, point) => sum + value * place(point), 0) / total;
  return {
    right: mean((point) => (point % WIDTH) + 0.5 - WIDTH / 2),
    up: mean((point) => HEIGHT / 2 - Math.floor(point / WIDTH) - 0.5),
  };
}

async function measurePoints(
  renderer: WebGPURenderer,
  { scene, draw }: Room,
  lens: Lens,
): Promise<readonly LensPoint[]> {
  const points: LensPoint[] = [];
  for (const angle of ANGLES_DEG) {
    for (const direction of DIRECTIONS_DEG) {
      const ball = ballAt(angle, direction);
      Object.assign(scene, { background: new Color(0, 0, 0) });
      scene.add(ball);
      await draw(lens);
      scene.remove(ball);
      const light = luminances(renderer.domElement);
      if (light.some((value) => value > 0)) {
        const at = { angleRad: angle * DEG, directionRad: direction * DEG };
        points.push({ ...at, ...middleOf(light) });
      }
    }
  }
  return points;
}

/** The brightness of an even sky along the picture's diagonal. */
async function measureSky(
  renderer: WebGPURenderer,
  { scene, draw }: Room,
  lens: Lens,
): Promise<LensView['sky']> {
  Object.assign(scene, { background: new Color(0.9, 0.9, 0.9) });
  await draw(lens);
  const light = luminances(renderer.domElement);
  const at = (column: number, row: number): number => light[row * WIDTH + column] ?? Number.NaN;
  const middle = at(WIDTH / 2, HEIGHT / 2);
  return Array.from({ length: 9 }, (_, step) => {
    const [column, row] = [WIDTH, HEIGHT].map((size) => Math.floor(((step + 1) / 10) * size));
    return {
      right: (column ?? 0) + 0.5 - WIDTH / 2,
      up: HEIGHT / 2 - (row ?? 0) - 0.5,
      light: at(column ?? 0, row ?? 0) / middle,
    };
  });
}

/**
 * Measures three lenses, and compares drawing `scene` in one step and in two. `look` chooses what of the
 * ground is drawn, each time the camera sees more or less.
 */
export async function measureLens(
  renderer: WebGPURenderer,
  scene: Scene,
  camera: PerspectiveCamera,
  look: () => void,
): Promise<LensViews> {
  // The camera's own film has more contrast, in which the same edges differ more.
  Object.assign(renderer, { toneMapping: AgXToneMapping });
  const draw = drawingOf(renderer, scene, camera, look);
  const drawn = async (bend: number): Promise<Uint8ClampedArray> => {
    await draw({ bend, fovDeg: camera.fov });
    return levels(renderer.domElement);
  };
  await drawn(0);
  await drawn(LEAST_BEND);
  const straight = await drawn(0);
  const apart = (other: Uint8ClampedArray): number =>
    other.filter((level, at) => Math.abs(level - (straight[at] ?? 0)) > SEEN).length / other.length;
  const leastBent = apart(await drawn(LEAST_BEND));
  Object.assign(renderer, { toneMapping: LinearToneMapping, toneMappingExposure: 1 });
  const room = roomOf(renderer);
  const views: LensView[] = [];
  for (const lens of LENSES) {
    const points = await measurePoints(renderer, room, lens);
    views.push({ ...lens, points, sky: await measureSky(renderer, room, lens) });
  }
  return { widthPoints: WIDTH, heightPoints: HEIGHT, views, leastBent };
}
