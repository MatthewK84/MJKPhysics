/**
 * Flat pictures of a plant, which stand in for it from afar (#63). When the page starts, the graphics card
 * draws the plant from eight sides and three heights, once in its colors and once with which way each point
 * faces, so that the sun lights the pictures as it lights the plant.
 */
import { normalLocal, vec4 } from 'three/tsl';
import {
  Color,
  HalfFloatType,
  LinearFilter,
  LinearMipmapLinearFilter,
  Mesh,
  MeshBasicNodeMaterial,
  DoubleSide,
  OrthographicCamera,
  RenderTarget,
  Scene,
  Vector3,
} from 'three/webgpu';
import type { BufferGeometry, Texture, WebGPURenderer } from 'three/webgpu';

import type { Foliage } from './foliage.ts';

/** Sides around a plant, and heights to look from: 0°, 30° and 60° above the horizon. */
export const VIEWS = { sides: 8, heights: 3, stepRad: Math.PI / 6 } as const;
/** Half of what one picture shows, in plant heights, around the plant's middle. */
export const HALF_VIEW = 0.62;
const POINTS = 128;

/**
 * The pictures of a plant: its colors, and which way it faces as colors from 0 to 1. Between leaves and nothing
 * both are thinner by as much as their alpha.
 */
export interface Impostor {
  readonly color: Texture;
  readonly facing: Texture;
}

function emptyAtlas(): RenderTarget {
  const atlas = new RenderTarget(VIEWS.sides * POINTS, VIEWS.heights * POINTS, {
    type: HalfFloatType,
    magFilter: LinearFilter,
    minFilter: LinearMipmapLinearFilter,
    generateMipmaps: true,
  });
  atlas.texture.anisotropy = 4;
  return atlas;
}

/** The direction from a plant's middle to the eye of a picture. */
export function eyeOf(side: number, height: number): Vector3 {
  const [around, up] = [(side * 2 * Math.PI) / VIEWS.sides, height * VIEWS.stepRad];
  return new Vector3(
    Math.cos(around) * Math.cos(up),
    Math.sin(up),
    Math.sin(around) * Math.cos(up),
  );
}

/** Draws `scene` from every side into an atlas, whose rows count from below. */
function drawViews(renderer: WebGPURenderer, scene: Scene): Texture {
  const atlas = emptyAtlas();
  const camera = new OrthographicCamera(-HALF_VIEW, HALF_VIEW, HALF_VIEW, -HALF_VIEW, 0.1, 6);
  const middle = new Vector3(0, 0.5, 0);
  for (let view = 0; view < VIEWS.sides * VIEWS.heights; view += 1) {
    const [side, height] = [view % VIEWS.sides, Math.floor(view / VIEWS.sides)];
    camera.position.copy(eyeOf(side, height)).multiplyScalar(3).add(middle);
    camera.lookAt(middle);
    // The rows of a target count from above.
    const row = VIEWS.heights - 1 - height;
    atlas.viewport.set(side * POINTS, row * POINTS, POINTS, POINTS);
    atlas.scissor.copy(atlas.viewport);
    // WebGPU always clears all of a target, so only the first picture does, and may.
    atlas.scissorTest = view > 0;
    Object.assign(renderer, { autoClear: view === 0 });
    renderer.setRenderTarget(atlas);
    renderer.render(scene, camera);
  }
  return atlas.texture;
}

/** Pictures the plant with this `shape` and `surface`. */
export function impostorOf(
  renderer: WebGPURenderer,
  shape: BufferGeometry,
  { color, isThere }: Foliage,
): Impostor {
  const before = {
    target: renderer.getRenderTarget(),
    clear: renderer.getClearColor(new Color()),
    alpha: renderer.getClearAlpha(),
    isClearing: renderer.autoClear,
  };
  const draw = (seen: MeshBasicNodeMaterial['fragmentNode']): Texture => {
    const material = new MeshBasicNodeMaterial({ side: DoubleSide });
    material.fragmentNode = seen;
    material.maskNode = isThere;
    const scene = new Scene();
    scene.add(new Mesh(shape, material));
    return drawViews(renderer, scene);
  };
  // What is empty is 0 in every channel, so that a color over its alpha is that of the leaves alone.
  renderer.setClearColor(new Color(0, 0, 0), 0);
  const colors = draw(vec4(color, 1));
  const facing = draw(vec4(normalLocal.normalize().mul(0.5).add(0.5), 1));
  renderer.setClearColor(before.clear, before.alpha);
  Object.assign(renderer, { autoClear: before.isClearing });
  renderer.setRenderTarget(before.target);
  return { color: colors, facing };
}
