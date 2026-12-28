/** Draws the dust and the spray that hovering rotors raise, seen from above, for raised.spec.ts (#67). */
import { float, positionWorld, screenUV, vec2, vec4 } from 'three/tsl';
import {
  AdditiveBlending,
  Color,
  DataUtils,
  HalfFloatType,
  Mesh,
  MeshBasicNodeMaterial,
  OrthographicCamera,
  PerspectiveCamera,
  PlaneGeometry,
  RenderTarget,
  Scene,
} from 'three/webgpu';
import type { Camera, Node, WebGPURenderer } from 'three/webgpu';

import {
  EVERY_S,
  LASTS_S,
  SPRAY,
  dustRate,
  outM,
  raisedKgS,
  ringEnd,
  ringsAt,
  sprayRate,
} from '../../../src/downwash/raised.ts';
import {
  dustRateNode,
  outNode,
  ringEndNode,
  sprayRateNode,
} from '../../../src/downwash/raised-nodes.ts';
import { Raising } from '../../../src/downwash/raising.ts';
import { washOf } from '../../../src/downwash/wash.ts';
import type { MapVector, Wash } from '../../../src/downwash/wash.ts';
import { Ground } from '../../../src/ground/ground.ts';
import { POND } from '../../../src/ground/marks.ts';
import { qualityOf } from '../../../src/quality/tiers.ts';
import type { RaisedView } from './results.ts';
import { started } from './still.ts';

const SIDE = 256;
const PLAIN = new Color(1, 1, 1);
/** The map of the formulas has air of up to this speed, and ages up to `LASTS_S`. */
const FASTEST_MS = 20;
/** The largest of what the four channels have, so that each fits a number of 16 bits. */
const LARGEST = [0.1, 1, 4, 10] as const;
/** Two quadrotors as heavy as they are, which hover this many radii of all their disks up. */
const RADII = 3;
const X500 = { pushN: 19.6, areaM2: 0.2027 } as const;
const CRAZYFLIE = { pushN: 0.27, areaM2: 0.00694 } as const;
/** The middle of a patch of worn soil, and one of the apron, away from its joints. */
const SOIL: MapVector = [-18.5, -1.5];
const CONCRETE: MapVector = [6, 6];

/** Row after row, the four numbers of each point of a picture of `scene`. */
async function numbersOf(
  renderer: WebGPURenderer,
  scene: Scene,
  camera: Camera,
): Promise<Float64Array> {
  const target = new RenderTarget(SIDE, SIDE, { type: HalfFloatType });
  renderer.setRenderTarget(target);
  renderer.setClearColor(0, 0);
  renderer.render(scene, camera);
  const values = await renderer.readRenderTargetPixelsAsync(target, 0, 0, SIDE, SIDE);
  target.dispose();
  return Float64Array.from(values, (value) => DataUtils.fromHalfFloat(value));
}

/** The formulas over speed to the right and age upward, against those of the page. */
async function formulas(renderer: WebGPURenderer): Promise<RaisedView['formulas']> {
  const material = new MeshBasicNodeMaterial();
  material.vertexNode = vec4(vec2(positionWorld.x, positionWorld.y), 0, 1);
  const [speed, age] = [screenUV.x.mul(FASTEST_MS), screenUV.y.mul(LASTS_S)];
  const wash = vec4(0, 0, 0.5, speed);
  const channels = [
    dustRateNode(speed),
    sprayRateNode(speed),
    ringEndNode(speed),
    outNode(wash, float(0.8), float(0.7), age),
  ].map((value, index) => value.div(LARGEST[index] ?? 1));
  const [first, second, third, fourth] = channels as [
    Node<'float'>,
    Node<'float'>,
    Node<'float'>,
    Node<'float'>,
  ];
  material.fragmentNode = vec4(first, second, third, fourth);
  const scene = new Scene();
  const map = new Mesh(new PlaneGeometry(2, 2), material);
  map.frustumCulled = false;
  scene.add(map);
  const numbers = await numbersOf(renderer, scene, new PerspectiveCamera());
  const expected = (point: number, isUp: boolean): readonly number[] => {
    const peakMS = (((point % SIDE) + 0.5) / SIDE) * FASTEST_MS;
    const row = (Math.floor(point / SIDE) + 0.5) / SIDE;
    const own: Wash = { at: [0, 0], peakM: 0.5, peakMS };
    const ageS = (isUp ? 1 - row : row) * LASTS_S;
    const end = Math.max(ringEnd(own), 1);
    return [dustRate(peakMS), sprayRate(peakMS), end, outM(own, 0.8, 0.7, ageS)];
  };
  // Which row comes first depends on the graphics interface.
  const isUp = renderer.coordinateSystem === 2000;
  return ['dust', 'spray', 'end', 'out'].map((name, channel) => {
    const largest = LARGEST[channel] ?? 1;
    const off = Array.from({ length: SIDE * SIDE }, (_, point) =>
      Math.abs(
        (numbers[4 * point + channel] ?? 0) - (expected(point, isUp)[channel] ?? 0) / largest,
      ),
    );
    return { name, off: off.reduce((most, value) => Math.max(most, value), 0) };
  });
}

/** Rotors that hover above `at` in still air. */
function hovering({ pushN, areaM2 }: typeof X500 | typeof CRAZYFLIE, at: MapVector): Wash {
  const heightM = RADII * Math.sqrt(areaM2 / Math.PI);
  return washOf({ at, heightM, pushN, areaM2, pastMS: [0, 0] });
}

/** The exponents of the light that comes through what `wash` raises, on a square `wideM` wide around it. */
async function thickness(
  renderer: WebGPURenderer,
  wash: Wash,
  wideM: number,
): Promise<readonly number[]> {
  const { ground: groundQuality, raised } = qualityOf('high');
  const colors = {
    grass: PLAIN,
    soil: PLAIN,
    forest: PLAIN,
    rock: PLAIN,
    concrete: PLAIN,
    asphalt: PLAIN,
    paint: PLAIN,
  };
  const raising = new Raising(new Ground(colors, groundQuality), colors, raised);
  raising.show(ringsAt(20, () => ({ wash, windMS: [0, 0] })));
  const material = new MeshBasicNodeMaterial({ transparent: true, depthWrite: false });
  material.blending = AdditiveBlending;
  material.positionNode = raising.position;
  material.fragmentNode = vec4(raising.thickness, 0, 0, 1);
  raising.mesh.material = material;
  const half = wideM / 2;
  const camera = new OrthographicCamera(-half, half, half, -half, 1, 100);
  camera.position.set(wash.at[1], 50, -wash.at[0]);
  camera.lookAt(wash.at[1], 0, -wash.at[0]);
  camera.updateMatrixWorld();
  const scene = new Scene();
  scene.add(raising.mesh);
  const numbers = await numbersOf(renderer, scene, camera);
  return Array.from({ length: SIDE * SIDE }, (_, point) => numbers[4 * point] ?? 0);
}

/** The light that the spray of the X500 stops, over what its mass stops while it is in the air. */
async function sprayOver(renderer: WebGPURenderer): Promise<number> {
  const wash = hovering(X500, [POND.north, POND.east]);
  const wideM = 24;
  const seen = await thickness(renderer, wash, wideM);
  const stoppedM2 = seen.reduce((sum, value) => sum + value, 0) * (wideM / SIDE) ** 2;
  const rings = ringsAt(20, () => ({ wash, windMS: [0, 0] }));
  const upS = rings.reduce((sum, { ageS }) => sum + EVERY_S * Math.exp(-ageS / SPRAY.staysS), 0);
  return stoppedM2 / (raisedKgS(wash, sprayRate) * upS * SPRAY.stopsM2);
}

/** The mean share of light that dust stops within 8 radii of the rotors, seen from above. */
async function dustOver(
  renderer: WebGPURenderer,
  rotors: typeof X500 | typeof CRAZYFLIE,
  at: MapVector,
): Promise<number> {
  const wideM = 16 * Math.sqrt(rotors.areaM2 / Math.PI);
  const seen = await thickness(renderer, hovering(rotors, at), wideM);
  const stopped = seen.filter((_, point) => {
    const [across, up] = [(point % SIDE) + 0.5, Math.floor(point / SIDE) + 0.5];
    return Math.hypot(across - SIDE / 2, up - SIDE / 2) < SIDE / 2;
  });
  return stopped.reduce((sum, value) => sum + 1 - Math.exp(-value), 0) / stopped.length;
}

async function run(): Promise<RaisedView> {
  const query = new URLSearchParams(location.search);
  const renderer = await started(query.get('graphics') !== 'webgpu');
  return {
    formulas: await formulas(renderer),
    spray: await sprayOver(renderer),
    dust: {
      x500: await dustOver(renderer, X500, SOIL),
      crazyflie: await dustOver(renderer, CRAZYFLIE, SOIL),
      paved: await dustOver(renderer, X500, CONCRETE),
    },
  };
}

const result = document.querySelector('#result');
run()
  .then((answer) => result?.replaceChildren(JSON.stringify(answer)))
  .catch((error: unknown) => result?.replaceChildren(JSON.stringify({ error: String(error) })));
