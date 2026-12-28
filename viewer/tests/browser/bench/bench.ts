/**
 * Draws the viewer's outdoors and measures what comes out, for light.spec.ts (#35).
 *
 * `?measure=card` lights a gray card with the sky and with the sun. `?measure=shadow` moves a
 * camera past the shadow of a Crazyflie. `?measure=calls` counts what each airframe costs to draw
 * (#36). `?measure=blur` and `?measure=steps` look along the axis of a turning propeller (#37),
 * `?measure=lens` through a fisheye (#38), and `?measure=outside&picture=` tries a model whose picture is outside it. The answer is JSON in `#result`.
 */
import {
  Color,
  LinearToneMapping,
  Mesh,
  MeshPhysicalNodeMaterial,
  PerspectiveCamera,
  PlaneGeometry,
  Vector3,
} from 'three/webgpu';
import type { Group, WebGPURenderer } from 'three/webgpu';

import '../../../src/styles/tokens.css';
import type { Vehicle } from '../../../src/airframe/build.ts';
import { loadAirframe } from '../../../src/airframe/load.ts';
import type { AirframeShape, PropellerShape } from '../../../src/airframe/shape.ts';
import { loadEngine } from '../../../src/engine.ts';
import { toRenderPosition } from '../../../src/frames.ts';
import type { RotorTurn } from '../../../src/interpolate.ts';
import { exposure as exposureOf } from '../../../src/light/camera.ts';
import { hourOf, sunAt } from '../../../src/light/time-of-day.ts';
import type { SunPlace } from '../../../src/light/time-of-day.ts';
import { Outdoors, startRenderer } from '../../../src/outdoors.ts';
import type { Graphics } from '../../../src/outdoors.ts';
import { builtInFiles } from '../../../src/physics/library.ts';
import { airframeText, scenarioText } from '../../../src/physics/scenario-files.ts';
import { USUAL_TIER, qualityOf } from '../../../src/quality/tiers.ts';
import { airframeColors } from '../../../src/tokens.ts';
import { testModel } from '../../test-model.ts';
import type { TestModel } from '../../test-model.ts';
import { measureLens } from './lens.ts';
import { HEIGHT, WIDTH, luminances } from './picture.ts';
import { blurSteps, blurViews } from './propeller.ts';
import type {
  AirframeCalls,
  BlurSteps,
  BlurViews,
  CardLight,
  LensViews,
  Refusal,
  ShadowView,
  ShadowViews,
} from './results.ts';

/** Pictures drawn before the first one measured: shaders and shadow maps take a few to be ready. */
const WARM_UP = 5;

const VEHICLE_HEIGHT_M = 2;
const VIEWS = 8;
/** How many places the vehicle slides to, and how far north and east each time, in meters. */
const PLACES = 24;
const SLIDE_M = [0.0023, 0.0031] as const;
/** The camera's move between two views: not a whole number of points of a shadow map. */
const MOVE_M = 0.00237;
/** A point of the picture this much darker than without the vehicle is in its shadow. */
const HALF_SHADOW = 0.6;

const CARD_ALBEDO = 0.5;

/** A scenario for each airframe. */
const AIRFRAMES = ['hover', 'crazyflie-hover', 'x500-hover'] as const;
/** The X500 with the test model for its body. */
const MODELED = 'x500-hover with a model';

/** A pair that turns each way standing still, and one that turns fast. */
const MIXED_TURNS: readonly RotorTurn[] = [0, 9000, 0, 9000].map((speedRadS) => ({
  angleRad: 0,
  speedRadS,
}));
const OPEN_S = 1 / 125;

/** Each picture by itself, so that nothing of the one before is measured. */
const GRAPHICS: Graphics = {
  forceWebGl2: true,
  quality: { ...qualityOf(USUAL_TIER), edges: 'samples' },
  timing: false,
};

interface Bench {
  readonly renderer: WebGPURenderer;
  readonly canvas: HTMLCanvasElement;
  readonly outdoors: Outdoors;
  readonly camera: PerspectiveCamera;
}

/** The shape of the airframe that the scenario called `name` flies. */
async function shapeOf(name: string): Promise<AirframeShape> {
  const engine = await loadEngine();
  const files = builtInFiles();
  const scenario = scenarioText(files, name);
  const airframe = airframeText(files, name, engine.airframeFile(scenario));
  return engine.airframeShape(scenario, airframe);
}

/** The vehicle that the scenario called `name` flies. */
async function vehicleOf(name: string): Promise<Vehicle> {
  return loadAirframe(await shapeOf(name), airframeColors());
}

/** The X500's propeller. */
async function x500Propeller(): Promise<PropellerShape> {
  const [propeller] = (await shapeOf('x500-hover')).propellers;
  if (propeller === undefined) {
    throw new Error('the X500 has no propeller');
  }
  return propeller;
}

/** The X500's propellers around the test model with `contents`. */
async function modeledVehicle(contents: TestModel): Promise<Vehicle> {
  const url = URL.createObjectURL(new Blob([testModel(contents)]));
  const shape = { ...(await shapeOf('x500-hover')), model: 'test.glb' };
  return loadAirframe(shape, airframeColors(), { 'test.glb': url });
}

/** Draws the scene in a frame of its own: three.js looks at lights and shadows once a frame. */
async function draw({ renderer, outdoors, camera }: Bench): Promise<void> {
  await new Promise(requestAnimationFrame);
  outdoors.ground.look(camera);
  renderer.render(outdoors.scene, camera);
}

/** Linear luminance from 0 to 1 of each point of the picture as it is now, row by row. */
async function picture(bench: Bench): Promise<Float64Array> {
  await draw(bench);
  return luminances(bench.canvas);
}

/** Draws until everything in the scene shows. */
async function warmUp(bench: Bench): Promise<void> {
  for (let drawn = 0; drawn < WARM_UP; drawn += 1) {
    await draw(bench);
  }
}

/** The illuminance on a level card, in kilolux, from its brightness in the middle. */
async function cardIlluminance(bench: Bench, exposure: number): Promise<number> {
  const middle = (await picture(bench))[(HEIGHT / 2) * WIDTH + WIDTH / 2] ?? 0;
  return (middle / exposure / CARD_ALBEDO) * Math.PI;
}

/** Lights a matte card with the sky alone, then with the sun alone. */
async function measureCard(bench: Bench): Promise<CardLight> {
  const { renderer, outdoors, camera } = bench;
  const { scene, sunlight } = outdoors;
  const card = new Mesh(
    new PlaneGeometry(2, 2),
    new MeshPhysicalNodeMaterial({ roughness: 1, specularIntensity: 0 }),
  );
  card.material.color.setScalar(CARD_ALBEDO);
  card.rotation.x = -Math.PI / 2;
  card.position.y = 5;
  scene.add(card);
  camera.position.set(0, 7, 0);
  camera.lookAt(card.position);
  await warmUp(bench);
  const sunKlx = sunlight.lamp.intensity;
  const measure = async (exposure: number): Promise<number> => {
    renderer.toneMapping = LinearToneMapping;
    renderer.toneMappingExposure = exposure;
    return cardIlluminance(bench, exposure);
  };
  sunlight.lamp.intensity = 0;
  const skyKlx = await measure(1 / 8);
  sunlight.lamp.intensity = sunKlx;
  scene.environmentIntensity = 0;
  return { skyKlx, sunKlx: await measure(1 / 32) };
}

/** Where on the ground a point of the picture is, and how much ground it covers, relatively. */
function groundAt(camera: PerspectiveCamera, point: number): { at: Vector3; area: number } {
  const across = ((point % WIDTH) + 0.5) / WIDTH;
  const down = (Math.floor(point / WIDTH) + 0.5) / HEIGHT;
  const ray = new Vector3(2 * across - 1, 1 - 2 * down, 0.5)
    .unproject(camera)
    .sub(camera.position)
    .normalize();
  const distance = -camera.position.y / ray.y;
  const depth = distance * ray.dot(camera.getWorldDirection(new Vector3()));
  return { at: ray.multiplyScalar(distance).add(camera.position), area: depth ** 3 };
}

/** Finds the vehicle's shadow by drawing the ground with and without it. */
async function viewShadow(bench: Bench, vehicle: Group): Promise<ShadowView> {
  const shaded = await picture(bench);
  bench.outdoors.scene.remove(vehicle);
  const plain = await picture(bench);
  bench.outdoors.scene.add(vehicle);
  const inside = Array.from(shaded, (value, point) => ({
    ratio: value / (plain[point] ?? 1),
    point,
  })).filter(({ ratio }) => ratio < HALF_SHADOW);
  const places = inside.map(({ point }) => groundAt(bench.camera, point));
  const total = places.reduce((sum, { area }) => sum + area, 0);
  const easts = places.map(({ at }) => at.x);
  const norths = places.map(({ at }) => -at.z);
  const middle = (values: readonly number[]): number =>
    values.reduce((sum, value, index) => sum + value * (places[index]?.area ?? 0), 0) / total;
  return {
    points: inside.length,
    darkest: Math.min(...inside.map(({ ratio }) => ratio)),
    north: middle(norths),
    east: middle(easts),
    widthM: Math.max(...easts) - Math.min(...easts),
  };
}

/**
 * Watches the shadow from about a meter away while the camera drifts, and then while the vehicle slides,
 * which moves it over the points of the shadow map.
 */
async function measureShadow(bench: Bench, { altitudeDeg }: SunPlace): Promise<ShadowViews> {
  const { group: vehicle } = await vehicleOf('crazyflie-hover');
  vehicle.position.set(...toRenderPosition([0, 0, -VEHICLE_HEIGHT_M]));
  bench.outdoors.scene.add(vehicle);
  const north = VEHICLE_HEIGHT_M / Math.tan((altitudeDeg * Math.PI) / 180);
  const target = new Vector3(...toRenderPosition([north, 0, 0]));
  const drift = (view: number): void => {
    bench.camera.position.set(0.2 + view * MOVE_M, 0.7, target.z + 0.7 + view * MOVE_M);
    bench.camera.lookAt(target);
  };
  drift(0);
  await warmUp(bench);
  const drifting: ShadowView[] = [];
  for (let view = 0; view < VIEWS; view += 1) {
    drift(view);
    drifting.push(await viewShadow(bench, vehicle));
  }
  drift(0);
  const slid: ShadowView[] = [];
  for (let place = 0; place < PLACES; place += 1) {
    const [ahead, aside] = [place * SLIDE_M[0], place * SLIDE_M[1]];
    vehicle.position.set(...toRenderPosition([ahead, aside, -VEHICLE_HEIGHT_M]));
    const seen = await viewShadow(bench, vehicle);
    slid.push({ ...seen, north: seen.north - ahead, east: seen.east - aside });
  }
  return { drifting, slid };
}

/** The draw calls of one picture. */
async function calls(bench: Bench): Promise<number> {
  await warmUp(bench);
  return bench.renderer.info.render.drawCalls;
}

/** Counts the draw calls each airframe adds, close to the camera. */
async function measureCalls(bench: Bench): Promise<readonly AirframeCalls[]> {
  const { scene, sunlight, ground } = bench.outdoors;
  bench.camera.position.set(0, 2.5, 2);
  bench.camera.lookAt(0, 2, 0);
  // What an airframe adds is the same without the ground, whose many triangles take a while.
  ground.mesh.visible = false;
  const counts: AirframeCalls[] = [];
  for (const scenario of [...AIRFRAMES, MODELED]) {
    const modeled = scenario === MODELED;
    const { group: vehicle, turn } = await (modeled
      ? modeledVehicle({ picture: true })
      : vehicleOf(scenario));
    // One slow rotor and faster ones show everything there is: blades and blur.
    turn(MIXED_TURNS, { openS: OPEN_S, readoutS: 0 });
    vehicle.position.set(0, 2, 0);
    const added = async (shadows: boolean): Promise<number> => {
      sunlight.lamp.castShadow = shadows;
      const without = await calls(bench);
      scene.add(vehicle);
      const together = await calls(bench);
      scene.remove(vehicle);
      return together - without;
    };
    counts.push({ scenario, calls: await added(false), withShadows: await added(true) });
  }
  return counts;
}

/** Looks at the X500 through several lenses. */
async function lensViews({ renderer, outdoors, camera }: Bench): Promise<LensViews> {
  const { group, turn } = await vehicleOf('x500-hover');
  group.position.set(0, 2, 0);
  // Partly blurred blades, bent by the rolling shutter, show if their rows go wrong.
  const turns = MIXED_TURNS.map((rotor) => ({ ...rotor, speedRadS: 600 }));
  turn(turns, { openS: 1 / 2000, readoutS: 1 / 50 });
  // Something behind the horizon, for this page does not draw the sky.
  Object.assign(outdoors.scene, { background: new Color(0.5, 0.6, 0.7) });
  outdoors.scene.add(group);
  camera.position.set(0.8, 2.6, 1.4);
  camera.lookAt(group.position);
  return measureLens(renderer, outdoors.scene, camera, () => {
    outdoors.ground.look(camera);
  });
}

/** What the viewer says to a model with a picture at `pictureUrl`, outside its file. */
async function refusal(pictureUrl: string): Promise<Refusal> {
  try {
    await modeledVehicle({ pictureUrl });
    return { refused: '' };
  } catch (error: unknown) {
    return { refused: String(error) };
  }
}

type Answer =
  BlurSteps | BlurViews | CardLight | LensViews | ShadowViews | readonly AirframeCalls[] | Refusal;

/** Shows another time of day first, so that what is measured has been changed once. */
function showWeathers(renderer: WebGPURenderer, outdoors: Outdoors, hour: number): void {
  outdoors.show({ hour: 9, fog: 'fog', clouds: 'none' });
  const settings = outdoors.show({ hour, fog: 'none', clouds: 'none' });
  Object.assign(renderer, { toneMappingExposure: exposureOf(settings) });
}

async function run(): Promise<Answer> {
  const query = new URLSearchParams(location.search);
  const canvas = document.querySelector('canvas');
  if (canvas === null) {
    throw new Error('no canvas');
  }
  const hour = hourOf(query.get('light') ?? 'noon');
  const renderer = await startRenderer(canvas, GRAPHICS);
  renderer.setSize(WIDTH, HEIGHT, false);
  const camera = new PerspectiveCamera(45, WIDTH / HEIGHT, 0.05, 6000);
  const bench: Bench = {
    renderer,
    canvas,
    camera,
    outdoors: new Outdoors(renderer, GRAPHICS.quality),
  };
  showWeathers(renderer, bench.outdoors, hour);
  switch (query.get('measure')) {
    case 'card':
      return measureCard(bench);
    case 'blur':
      return blurViews(renderer, await x500Propeller());
    case 'steps':
      return blurSteps(renderer, await x500Propeller());
    case 'lens':
      return lensViews(bench);
    case 'calls':
      return measureCalls(bench);
    case 'outside':
      return refusal(query.get('picture') ?? '');
    default:
      return measureShadow(bench, sunAt(hour));
  }
}

const result = document.querySelector('#result');
run()
  .then((answer) => result?.replaceChildren(JSON.stringify(answer)))
  .catch((error: unknown) => result?.replaceChildren(JSON.stringify({ error: String(error) })));
