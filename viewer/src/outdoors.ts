/** The outdoors around a flight: sun, sky, air, ground and markers, seen through a camera's settings. */
import {
  CustomToneMapping,
  Group,
  PCFShadowMap,
  Scene,
  Vector3,
  WebGPURenderer,
} from 'three/webgpu';
import type { Node, PerspectiveCamera } from 'three/webgpu';

import type { AirframeShape } from './airframe/shape.ts';
import { Clouds } from './clouds/clouds.ts';
import type { CloudName } from './clouds/cover.ts';
import { ringsAt } from './downwash/raised.ts';
import { Raising } from './downwash/raising.ts';
import { washUnder } from './downwash/under.ts';
import { toRenderPosition } from './frames.ts';
import type { RenderVector } from './frames.ts';
import { Ground } from './ground/ground.ts';
import type { Pose } from './interpolate.ts';
import type { CameraSettings } from './light/camera.ts';
import { buildSunlight } from './light/shadows.ts';
import type { Sunlight } from './light/shadows.ts';
import { cameraFor, sunAt } from './light/time-of-day.ts';
import type { SunPlace } from './light/time-of-day.ts';
import { buildMarkers } from './markers.ts';
import { developed } from './picture/film.ts';
import { STILL_AIR } from './plants/flow.ts';
import type { Wind } from './plants/flow.ts';
import { Plants } from './plants/plants.ts';
import type { Quality } from './quality/tiers.ts';
import { throughTheAir } from './sky/between.ts';
import { Air, ClearSky } from './sky/clear-sky.ts';
import { SkyDome } from './sky/dome.ts';
import { FogLight } from './sky/fog-light.ts';
import type { FogName } from './sky/fog.ts';
import type { Land, Rise } from './terrain/land.ts';
import { sceneColor } from './tokens.ts';

/** The direction of the sun on the screen's axes, of length 1. */
export function sunDirection({ altitudeDeg, azimuthDeg }: SunPlace): RenderVector {
  const altitude = (altitudeDeg * Math.PI) / 180;
  const azimuth = (azimuthDeg * Math.PI) / 180;
  return toRenderPosition([
    Math.cos(altitude) * Math.cos(azimuth),
    Math.cos(altitude) * Math.sin(azimuth),
    -Math.sin(altitude),
  ]);
}

/**
 * How many times as fast as 2 m above the ground the wind is where the clouds are. Friction slows it to about
 * 0.7 of that at 10 m, and by the logarithmic law over grass to 0.5 at 2 m.
 */
const FASTER_ALOFT = 2;

/** What the graphics are started for. */
export interface Graphics {
  /** Draw with WebGL2 even where the browser has WebGPU. */
  readonly forceWebGl2: boolean;
  readonly quality: Quality;
  /** Have the graphics card time each drawing pass. */
  readonly timing: boolean;
}

/** Starts the graphics on `canvas`. Fails if the browser has neither WebGPU nor WebGL2. */
export async function startRenderer(
  canvas: HTMLCanvasElement,
  { forceWebGl2, quality, timing }: Graphics,
): Promise<WebGPURenderer> {
  const renderer = new WebGPURenderer({
    canvas,
    antialias: quality.edges === 'samples',
    forceWebGL: forceWebGl2,
    trackTimestamp: timing,
    // Hills 10 km away and a rotor blade 1 cm away need more digits where it is far.
    reversedDepthBuffer: true,
  });
  await renderer.init();
  renderer.library.addToneMapping(developed, CustomToneMapping);
  renderer.toneMapping = CustomToneMapping;
  renderer.shadowMap.enabled = true;
  renderer.shadowMap.type = PCFShadowMap;
  return renderer;
}

/** Tells where the aircraft was at a moment before, if it is known. */
export type PoseReader = (timeS: number) => Pose | undefined;

/** What it is like outdoors. */
export interface Weather {
  /** The time of day, in hours after midnight. */
  readonly hour: number;
  readonly fog: FogName;
  readonly clouds: CloudName;
}

/** Tilts what stands on the `ground` about the start so that it rises as `rise` says. */
export function tilt(ground: Group, { north, east }: Rise): void {
  const up = new Vector3(...toRenderPosition([0 - north, 0 - east, -1])).normalize();
  ground.quaternion.setFromUnitVectors(new Vector3(0, 1, 0), up);
}

/** The scene around a flight, ready for a vehicle. */
export class Outdoors {
  readonly scene = new Scene();
  readonly sunlight: Sunlight;
  readonly ground: Ground;
  readonly #plants: Plants;
  readonly #clouds: Clouds | undefined;
  readonly #raising: Raising;
  /** What stands on the apron. */
  readonly markers: Group;
  readonly #air = new Air();
  readonly #dome: SkyDome;
  readonly #fog = new FogLight();
  readonly #apron = sceneColor('concrete');
  /** The sky at the hour before. */
  #before: { readonly hour: number; readonly sky: ClearSky } | undefined;
  #cloudsBefore: CloudName | undefined;
  #wind: Wind = STILL_AIR;

  /** Builds it for `renderer`. It is dark until it is shown a weather. */
  constructor(renderer: WebGPURenderer, quality: Quality) {
    const paint = sceneColor('paint');
    const colors = {
      grass: sceneColor('grass'),
      soil: sceneColor('soil'),
      forest: sceneColor('forest'),
      rock: sceneColor('rock'),
      concrete: this.#apron,
      asphalt: sceneColor('asphalt'),
      paint,
    };
    this.#dome = new SkyDome(renderer);
    this.sunlight = buildSunlight(quality);
    this.ground = new Ground(colors, quality.ground);
    const grown = {
      grass: colors.grass,
      pine: sceneColor('pine'),
      shrub: sceneColor('shrub'),
      bark: sceneColor('bark'),
    };
    this.#plants = new Plants(renderer, this.ground, grown, quality);
    this.#raising = new Raising(this.ground, colors, quality.raised);
    this.markers = buildMarkers(sceneColor('marker'), paint);
    if (quality.clouds !== undefined) {
      const hazeToward = (away: Node<'vec3'>): Node<'vec3'> => this.#dome.hazeToward(away);
      const clouds = new Clouds(renderer, quality.clouds, hazeToward);
      this.sunlight.shade((place) => clouds.field.sunAt(place));
      this.#clouds = clouds;
    }
    this.scene.fogNode = throughTheAir(this.#dome, this.#fog);
    const { lamp } = this.sunlight;
    const things = [this.ground.mesh, this.#plants.group, this.markers, this.#raising.mesh];
    this.scene.add(
      this.#dome.build(this.#fog, this.#clouds?.picture),
      lamp,
      lamp.target,
      ...things,
    );
  }

  /** Changes the light and the air to those of a weather. Gives the settings of a camera out in it. */
  show({ hour, fog, clouds }: Weather): CameraSettings {
    const place = sunAt(hour);
    const sun = sunDirection(place);
    const before = this.#before?.hour === hour ? this.#before.sky : undefined;
    const sky = before ?? new ClearSky(this.#air, place.altitudeDeg);
    this.#fog.show(fog, sky, sun);
    if (before === undefined) {
      this.#before = { hour, sky };
      this.sunlight.shine(sun, sky.sunKlx);
      // Flights stay over the apron, so its concrete is what lights a vehicle from below.
      this.scene.environment = this.#dome.show(sky, sun, this.#apron);
    }
    if (before === undefined || clouds !== this.#cloudsBefore) {
      this.#cloudsBefore = clouds;
      this.#clouds?.show(clouds, sky, sun);
    }
    return cameraFor(sky.groundKlx);
  }

  /** Has the ground be `land`, on which there may be an apron and a runway, and `wind` blow over it. */
  lay(land: Land, isPaved: boolean, wind: Wind = this.#wind): void {
    this.ground.show(land, isPaved);
    this.#plants.grow();
    this.#wind = wind;
    this.#plants.wind = wind;
  }

  /**
   * Moves the plants, the clouds and the dust to how they are when an aircraft of `shape` is at `pose`.
   * `poseAt` tells where it was before.
   */
  move(shape: AirframeShape, pose: Pose, poseAt: PoseReader): void {
    this.#plants.move(shape, pose);
    const { heightM } = this.ground.land;
    const rings = ringsAt(pose.timeS, (timeS) => {
      const then = poseAt(timeS);
      if (then === undefined) {
        return undefined;
      }
      const [north, east] = then.air.windMS;
      return { wash: washUnder(shape, then, heightM), windMS: [north, east] };
    });
    this.#raising.show(rings);
    const [north, east] = this.#wind.steadyMS;
    const farther = FASTER_ALOFT * pose.timeS;
    this.#clouds?.drift([north * farther, east * farther]);
  }

  /** Gets ready for a picture from `camera`. */
  look(camera: PerspectiveCamera): void {
    this.ground.look(camera);
    this.#plants.look(camera);
    this.#clouds?.look(camera);
  }
}
