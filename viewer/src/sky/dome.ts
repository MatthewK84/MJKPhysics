/** Draws a clear sky behind everything, and pictures it as the light on the scene (#64). */
import {
  acos,
  asin,
  cameraPosition,
  dot,
  float,
  length,
  max,
  min,
  mix,
  normalize,
  positionWorld,
  smoothstep,
  sqrt,
  texture,
  vec2,
  vec3,
} from 'three/tsl';
import {
  BackSide,
  CircleGeometry,
  Color,
  DataTexture,
  DataUtils,
  HalfFloatType,
  LinearFilter,
  Mesh,
  MeshBasicNodeMaterial,
  PMREMGenerator,
  RGBAFormat,
  Scene,
  SphereGeometry,
} from 'three/webgpu';
import type { Node, Texture, WebGPURenderer } from 'three/webgpu';

import type { RenderVector } from '../frames.ts';
import { VIEWS } from './clear-sky.ts';
import type { ClearSky } from './clear-sky.ts';
import { colorOf } from './color.ts';

/** How far from the start the sky is drawn, in meters: behind the last of the ground. */
const SKY_REACH_M = 58_000;
/** The widest ground in the picture that lights the scene, in meters. */
const GROUND_REACH_M = 4000;
/** Half the angle that the sun's disk fills, in radians, and how much of its edge is blurred. */
const SUN_RAD = (0.2666 * Math.PI) / 180;
const SUN_EDGE_RAD = SUN_RAD / 8;
/** The brightest a pixel gets, in kcd/m². The sun's disk is brighter than the buffers can hold. */
const BRIGHTEST = 10_000;

/** Pictures the table of `sky`: around from the sun to the right, up from the horizon. */
function pictureOf(sky: ClearSky): DataTexture {
  const rows = sky.rows.flatMap((color) => [...color, 1]);
  const values = Uint16Array.from(rows, (value) => DataUtils.toHalfFloat(value));
  const picture = new DataTexture(values, VIEWS.around, VIEWS.up, RGBAFormat, HalfFloatType);
  picture.minFilter = LinearFilter;
  picture.magFilter = LinearFilter;
  picture.needsUpdate = true;
  return picture;
}

/** A clear sky to draw, with the sun in one direction. */
export class SkyDome {
  readonly #sky: ClearSky;
  readonly #picture: DataTexture;
  readonly #sun: RenderVector;

  constructor(sky: ClearSky, sun: RenderVector) {
    this.#sky = sky;
    this.#picture = pictureOf(sky);
    this.#sun = sun;
  }

  /** The sky to look at, with the sun's disk. */
  build(): Mesh {
    const away = normalize(positionWorld.sub(cameraPosition));
    const angle = acos(min(dot(away, vec3(...this.#sun)), 1));
    const disk = smoothstep(SUN_RAD + SUN_EDGE_RAD, SUN_RAD - SUN_EDGE_RAD, angle);
    return this.#mesh(mix(this.#toward(away), vec3(BRIGHTEST), disk));
  }

  /** The horizon's color behind what is drawn: what distant ground fades to. */
  get haze(): Node<'vec3'> {
    const away = positionWorld.sub(cameraPosition);
    return this.#toward(normalize(vec3(away.x, 0, away.z)));
  }

  /**
   * Pictures the sky, over sunlit ground of the color `ground`, as the light it casts on everything.
   * The sun's own light is a lamp of its own, which casts shadows, so its disk is left out.
   */
  light(renderer: WebGPURenderer, ground: Color): Texture {
    // Light falling on a matte surface leaves it in all directions: luminance = color × lux / π.
    const { groundKlx } = this.#sky;
    const lit = colorOf((channel) => groundKlx[channel] / Math.PI);
    const floor = new Mesh(
      new CircleGeometry(GROUND_REACH_M),
      new MeshBasicNodeMaterial({ color: ground.clone().multiply(new Color(...lit)) }),
    );
    floor.rotation.x = -Math.PI / 2;
    floor.position.y = -1;
    const scene = new Scene();
    scene.add(this.#mesh(this.#toward(normalize(positionWorld))), floor);
    const generator = new PMREMGenerator(renderer);
    const { texture: light } = generator.fromScene(scene, 0, 0.1, 2 * SKY_REACH_M);
    generator.dispose();
    return light;
  }

  /** The sky's luminance in `direction`, of length 1. Below the horizon it is that of the horizon. */
  #toward(direction: Node<'vec3'>): Node<'vec3'> {
    const [sunX, , sunZ] = this.#sun;
    const level = direction.xz;
    const sun = normalize(vec2(sunX, sunZ));
    const turn = dot(level, sun).div(max(length(level), 1e-6));
    const around = acos(turn.clamp(-1, 1)).div(Math.PI);
    const up = asin(direction.y.clamp(0, 1)).div(Math.PI / 2);
    // Half a point in from each edge, where the first and the last numbers of the table are.
    const place = (share: Node<'float'>, count: number): Node<'float'> =>
      sqrt(share)
        .mul(count - 1)
        .add(0.5)
        .div(float(count));
    return texture(this.#picture, vec2(place(around, VIEWS.around), place(up, VIEWS.up))).rgb;
  }

  #mesh(color: Node<'vec3'>): Mesh {
    const material = new MeshBasicNodeMaterial({ side: BackSide, depthWrite: false });
    material.colorNode = color;
    material.fog = false;
    const dome = new Mesh(new SphereGeometry(SKY_REACH_M), material);
    dome.name = 'Sky';
    dome.frustumCulled = false;
    // Drawn after the solid things, it takes no time where they hide it.
    dome.renderOrder = 1;
    return dome;
  }
}
