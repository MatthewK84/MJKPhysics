/** Draws a clear sky behind everything, and pictures it as the light on the scene (#64). */
import {
  acos,
  asin,
  cameraPosition,
  dot,
  exp,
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
  uniform,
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
  Vector3,
} from 'three/webgpu';
import type { CubeRenderTarget, Node, Texture, WebGPURenderer } from 'three/webgpu';

import type { RenderVector } from '../frames.ts';
import { VIEWS } from './clear-sky.ts';
import type { ClearSky } from './clear-sky.ts';
import { colorOf } from './color.ts';
import type { FogLight } from './fog-light.ts';

/** How far from the start the sky is drawn, in meters: behind the last of the ground. */
const SKY_REACH_M = 58_000;
/** The widest ground in the picture that lights the scene, in meters. */
const GROUND_REACH_M = 4000;
/** Half the angle that the sun's disk fills, in radians, and how much of its edge is blurred. */
const SUN_RAD = (0.2666 * Math.PI) / 180;
const SUN_EDGE_RAD = SUN_RAD / 8;
/** The brightest a pixel gets, in kcd/m². The sun's disk is brighter than the buffers can hold. */
const BRIGHTEST = 10_000;

/** An empty picture of the sky: around from the sun to the right, up from the horizon. */
function emptyPicture(): DataTexture {
  const values = new Uint16Array(4 * VIEWS.around * VIEWS.up);
  const picture = new DataTexture(values, VIEWS.around, VIEWS.up, RGBAFormat, HalfFloatType);
  picture.minFilter = LinearFilter;
  picture.magFilter = LinearFilter;
  return picture;
}

/** A clear sky to draw, which can be another one from one picture to the next. */
export class SkyDome {
  readonly #values: Uint16Array;
  readonly #picture: DataTexture;
  readonly #sun = uniform(new Vector3());
  readonly #floor = new MeshBasicNodeMaterial();
  readonly #surroundings = new Scene();
  readonly #generator: PMREMGenerator;
  #light: CubeRenderTarget | undefined;

  constructor(renderer: WebGPURenderer) {
    this.#picture = emptyPicture();
    this.#values = new Uint16Array(4 * VIEWS.around * VIEWS.up);
    this.#generator = new PMREMGenerator(renderer);
    const floor = new Mesh(new CircleGeometry(GROUND_REACH_M), this.#floor);
    floor.rotation.x = -Math.PI / 2;
    floor.position.y = -1;
    this.#surroundings.add(this.#mesh(this.#toward(normalize(positionWorld))), floor);
  }

  /**
   * Shows `sky` with the sun in the direction `sun`. Gives the light it casts on everything, over sunlit
   * ground of the color `ground`. The sun's own light is a lamp of its own, which casts shadows, so its disk
   * is left out.
   */
  show(sky: ClearSky, sun: RenderVector, ground: Color): Texture {
    this.#values.set(
      sky.rows.flatMap((color) => [...color, 1]).map((value) => DataUtils.toHalfFloat(value)),
    );
    this.#picture.image = { data: this.#values, width: VIEWS.around, height: VIEWS.up };
    this.#picture.needsUpdate = true;
    this.#sun.value.set(...sun);
    // Light falling on a matte surface leaves it in all directions: luminance = color × lux / π.
    const lit = colorOf((channel) => sky.groundKlx[channel] / Math.PI);
    this.#floor.color.copy(ground).multiply(new Color(...lit));
    const target = this.#light === undefined ? {} : { renderTarget: this.#light };
    const reach = 2 * SKY_REACH_M;
    this.#light = this.#generator.fromScene(this.#surroundings, 0, 0.1, reach, target);
    return this.#light.texture;
  }

  /** The sky to look at, with the sun's disk, behind `clouds` if there may be any, and `fog`. */
  build(fog: FogLight, clouds?: Node<'vec4'>): Mesh {
    const away = normalize(positionWorld.sub(cameraPosition));
    const angle = acos(min(dot(away, vec3(this.#sun)), 1));
    const disk = smoothstep(SUN_RAD + SUN_EDGE_RAD, SUN_RAD - SUN_EDGE_RAD, angle);
    const clear = mix(this.#toward(away), vec3(BRIGHTEST), disk);
    const behind = clouds === undefined ? clear : clear.mul(clouds.w).add(clouds.xyz);
    const left = exp(fog.above(cameraPosition.y, away.y).negate());
    return this.#mesh(mix(fog.toward(away), behind, left));
  }

  /** The horizon's color behind what is drawn: what distant ground fades to. */
  get haze(): Node<'vec3'> {
    return this.hazeToward(positionWorld.sub(cameraPosition));
  }

  /** The color of the horizon under a direction, or above it. */
  hazeToward(away: Node<'vec3'>): Node<'vec3'> {
    return this.#toward(normalize(vec3(away.x, 0, away.z)));
  }

  /** The sky's luminance in `direction`, of length 1. Below the horizon it is that of the horizon. */
  #toward(direction: Node<'vec3'>): Node<'vec3'> {
    const level = direction.xz;
    const sun = normalize(vec3(this.#sun).xz);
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
