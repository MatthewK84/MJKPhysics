/** The outdoors around a flight: sun, sky, ground and markers, seen through a camera's settings. */
import { exp, float, fog, positionView } from 'three/tsl';
import {
  CustomToneMapping,
  Group,
  PCFShadowMap,
  Scene,
  Vector3,
  WebGPURenderer,
} from 'three/webgpu';

import type { RenderVector } from './frames.ts';
import { toRenderPosition } from './frames.ts';
import { Ground } from './ground/ground.ts';
import { exposure } from './light/camera.ts';
import type { Daylight } from './light/presets.ts';
import { buildSunlight } from './light/shadows.ts';
import type { Sunlight } from './light/shadows.ts';
import { buildMarkers } from './markers.ts';
import { developed } from './picture/film.ts';
import type { Quality } from './quality/tiers.ts';
import { Air, ClearSky } from './sky/clear-sky.ts';
import { SkyDome } from './sky/dome.ts';
import type { Rise } from './terrain/land.ts';
import { sceneColor } from './tokens.ts';

/** How far one sees on a clear day, in meters: dark things there keep 2% of their contrast. */
const VISIBILITY_M = 40_000;

/** The direction of the sun on the screen's axes, of length 1. */
export function sunDirection({ altitudeDeg, azimuthDeg }: Daylight): RenderVector {
  const altitude = (altitudeDeg * Math.PI) / 180;
  const azimuth = (azimuthDeg * Math.PI) / 180;
  return toRenderPosition([
    Math.cos(altitude) * Math.cos(azimuth),
    Math.cos(altitude) * Math.sin(azimuth),
    -Math.sin(altitude),
  ]);
}

/** What the graphics are started for. */
export interface Graphics {
  /** Draw with WebGL2 even where the browser has WebGPU. */
  readonly forceWebGl2: boolean;
  readonly quality: Quality;
  /** Have the graphics card time each drawing pass. */
  readonly timing: boolean;
}

/**
 * Starts the graphics on `canvas`, set to show luminance in kcd/m² as a camera set for `daylight`
 * would. Fails if the browser has neither WebGPU nor WebGL2.
 */
export async function startRenderer(
  canvas: HTMLCanvasElement,
  daylight: Daylight,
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
  renderer.toneMappingExposure = exposure(daylight.camera);
  renderer.shadowMap.enabled = true;
  renderer.shadowMap.type = PCFShadowMap;
  return renderer;
}

/** A lit scene, ready for a vehicle. */
export interface Outdoors {
  readonly scene: Scene;
  readonly sunlight: Sunlight;
  readonly ground: Ground;
  /** What stands on the apron. */
  readonly markers: Group;
}

/** Tilts what stands on the `ground` about the start so that it rises as `rise` says. */
export function tilt(ground: Group, { north, east }: Rise): void {
  const up = new Vector3(...toRenderPosition([0 - north, 0 - east, -1])).normalize();
  ground.quaternion.setFromUnitVectors(new Vector3(0, 1, 0), up);
}

/** Builds the scene around a flight, lit for `daylight`. */
export function buildOutdoors(
  renderer: WebGPURenderer,
  daylight: Daylight,
  quality: Quality,
): Outdoors {
  const sun = sunDirection(daylight);
  const sky = new ClearSky(new Air(), daylight.altitudeDeg);
  const dome = new SkyDome(sky, sun);
  const concrete = sceneColor('concrete');
  const paint = sceneColor('paint');
  const sunlight = buildSunlight(sun, sky.sunKlx, quality);
  const scene = new Scene();
  // Flights stay over the apron, so its concrete is what lights a vehicle from below.
  scene.environment = dome.light(renderer, concrete);
  const clear = exp(positionView.length().mul(Math.log(0.02) / VISIBILITY_M));
  scene.fogNode = fog(dome.haze, float(1).sub(clear));
  const colors = {
    grass: sceneColor('grass'),
    soil: sceneColor('soil'),
    forest: sceneColor('forest'),
    rock: sceneColor('rock'),
    concrete,
    asphalt: sceneColor('asphalt'),
    paint,
  };
  const ground = new Ground(colors, quality.ground);
  const markers = buildMarkers(sceneColor('marker'), paint);
  scene.add(dome.build(), sunlight.lamp, sunlight.lamp.target, ground.mesh, markers);
  return { scene, sunlight, ground, markers };
}
