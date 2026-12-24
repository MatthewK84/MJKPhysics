/** Measures where a lens puts things in the picture, and how it darkens the edge (#38). */
import {
  Color,
  LinearToneMapping,
  Mesh,
  MeshBasicNodeMaterial,
  PerspectiveCamera,
  Scene,
  SphereGeometry,
} from 'three/webgpu';
import type { WebGPURenderer } from 'three/webgpu';

import { LensPass } from '../../../src/cameras/lens-pass.ts';
import { HEIGHT, WIDTH, levels, luminances } from './picture.ts';
import type { LensPoint, LensView, LensViews } from './results.ts';

const ANGLES_DEG = [10, 25, 40, 50, 58];
const DIRECTIONS_DEG = [0, 30, 160, 205, 340];
const BALL_DEG = 0.7;
/** From an ordinary lens to a fisheye, each with the angle it sees from bottom to top. */
const LENSES = [
  { bend: 0, fovDeg: 90 },
  { bend: 0.5, fovDeg: 80 },
  { bend: 1, fovDeg: 80 },
];
const DEG = Math.PI / 180;
const FAR_M = 10;

/** Draws a scene straight, and through a lens. */
interface Lenses {
  readonly straight: (scene: Scene, camera: PerspectiveCamera) => Promise<void>;
  readonly bent: (scene: Scene, camera: PerspectiveCamera, lens: Lens) => Promise<void>;
}

interface Lens {
  readonly bend: number;
  readonly fovDeg: number;
}

function lensesOf(renderer: WebGPURenderer): Lenses {
  const pass = new LensPass(renderer);
  return {
    straight: async (scene, camera): Promise<void> => {
      await new Promise(requestAnimationFrame);
      renderer.render(scene, camera);
    },
    bent: async (scene, camera, lens): Promise<void> => {
      await new Promise(requestAnimationFrame);
      const seen = camera.fov;
      const see = (fovDeg: number): void => {
        Object.assign(camera, { fov: fovDeg });
        camera.updateProjectionMatrix();
      };
      pass.render(scene, camera, lens, see);
      see(seen);
    },
  };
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
  { bent }: Lenses,
  lens: Lens,
): Promise<readonly LensPoint[]> {
  const camera = new PerspectiveCamera(45, WIDTH / HEIGHT, 0.1, 100);
  const points: LensPoint[] = [];
  for (const angle of ANGLES_DEG) {
    for (const direction of DIRECTIONS_DEG) {
      const scene = new Scene();
      scene.background = new Color(0, 0, 0);
      scene.add(ballAt(angle, direction));
      await bent(scene, camera, lens);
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
  { bent }: Lenses,
  lens: Lens,
): Promise<LensView['sky']> {
  const scene = new Scene();
  scene.background = new Color(0.9, 0.9, 0.9);
  await bent(scene, new PerspectiveCamera(45, WIDTH / HEIGHT, 0.1, 100), lens);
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

/** Measures three lenses, and compares drawing `scene` in one step and in two. */
export async function measureLens(
  renderer: WebGPURenderer,
  scene: Scene,
  camera: PerspectiveCamera,
): Promise<LensViews> {
  const lenses = lensesOf(renderer);
  const drawn = async (bend: number | undefined): Promise<Uint8ClampedArray> => {
    await (bend === undefined
      ? lenses.straight(scene, camera)
      : lenses.bent(scene, camera, { bend, fovDeg: camera.fov }));
    return levels(renderer.domElement);
  };
  await drawn(undefined);
  await drawn(0);
  const straight = await drawn(undefined);
  const apart = (other: Uint8ClampedArray): number =>
    other.filter((level, at) => Math.abs(level - (straight[at] ?? 0)) > 1).length / other.length;
  const [unbent, leastBent] = [apart(await drawn(0)), apart(await drawn(0.0001))];
  Object.assign(renderer, { toneMapping: LinearToneMapping, toneMappingExposure: 1 });
  const views: LensView[] = [];
  for (const lens of LENSES) {
    const points = await measurePoints(renderer, lenses, lens);
    views.push({ ...lens, points, sky: await measureSky(renderer, lenses, lens) });
  }
  return { widthPoints: WIDTH, heightPoints: HEIGHT, views, unbent, leastBent };
}
