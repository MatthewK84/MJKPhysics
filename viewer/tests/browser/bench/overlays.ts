/**
 * Draws the debug overlays alone and measures them, for overlays.spec.ts (#41).
 *
 * `?measure=arrows` finds each arrow in pictures of a made-up row, whose forces don't add up, through
 * an ordinary lens and a fisheye. `?measure=cost&overlays=disks,flow` times those over a real flight. The answer is
 * JSON in `#result`.
 */
import { Color, PerspectiveCamera, Scene } from 'three/webgpu';
import type { WebGPURenderer } from 'three/webgpu';

import type { AirframeShape } from '../../../src/airframe/shape.ts';
import { frameOf, straightness } from '../../../src/cameras/lens.ts';
import { PicturePipeline } from '../../../src/picture/pipeline.ts';
import { NO_AIR } from '../../../src/interpolate.ts';
import type { Pose } from '../../../src/interpolate.ts';
import { exposure } from '../../../src/light/camera.ts';
import { startRenderer } from '../../../src/outdoors.ts';
import { Overlays } from '../../../src/overlays.ts';
import { Figure } from '../../../src/overlays/figure.ts';
import type { Moment } from '../../../src/overlays/figure.ts';
import { overlaysCalled } from '../../../src/overlays/names.ts';
import type { OverlayName } from '../../../src/overlays/names.ts';
import { paletteFor } from '../../../src/overlays/palette.ts';
import { USUAL_TIER, qualityOf } from '../../../src/quality/tiers.ts';
import { History } from '../../../src/time/history.ts';
import { tokenColor } from '../../../src/tokens.ts';
import { FROM_MS, PICTURES, PICTURE_MS, answerWith, flown, layOut, summary } from './flown.ts';
import { levels } from './picture.ts';
import { ARROWS_PICTURE, AWAY_M, MADE_UP } from './results.ts';
import type { ArrowView, OverlayCost } from './results.ts';
import { PLAIN } from './still.ts';

/** Large enough for an arrow to be a few points wide. */
const { width: WIDTH, height: HEIGHT } = ARROWS_PICTURE;
/** The brightness that a camera set for noon gives a picture. */
const EXPOSURE = exposure({ aperture: 13, shutterS: 1 / 125, iso: 100 });
/** Pictures before the first one timed: shaders take a few to be ready. */
const WARM_UP = 20;
/** Levels of red, green or blue that a point may be from a color to count as painted with it. */
const SAME = 6;
/** The made-up moment has none. */
const NO_LOADS = { rotors: 1, rings: 1, sectors: 1, strips: 1 };
const LENSES = [
  { bend: 0, fovDeg: 60 },
  { bend: 1, fovDeg: 60 },
];
/** A quarter turn to the right: the front points east. */
const POSE: Pose = {
  timeS: 0,
  position: [0, 0, 0],
  attitude: [Math.SQRT1_2, 0, 0, Math.SQRT1_2],
  rotors: [],
  surfaces: [],
  loose: { parts: [] },
  air: NO_AIR,
};

/** An arrow to look for: its overlay and its color's token. */
interface Sought {
  readonly name: string;
  readonly overlay: OverlayName;
  readonly token: string;
}

const SOUGHT: readonly Sought[] = [
  { name: 'drag', overlay: 'drag', token: 'overlay-force' },
  { name: 'aero_force', overlay: 'force', token: 'overlay-force' },
  { name: 'aero_moment', overlay: 'moment', token: 'overlay-moment' },
  { name: 'velocity', overlay: 'velocity', token: 'overlay-velocity' },
  { name: 'rotor_force_0', overlay: 'thrust', token: 'line-rotor-0' },
  { name: 'x', overlay: 'body', token: 'line-roll' },
];

/** The made-up row. What it leaves out is 0. */
function madeUpRow(fields: readonly string[]): Float64Array {
  return Float64Array.from(fields, (name) => MADE_UP[name] ?? 0);
}

/** Every point of the picture in the color of `token`, in points from the middle. */
function painted(canvas: HTMLCanvasElement, token: string): readonly (readonly [number, number])[] {
  const data = levels(canvas);
  const rgb = [1, 3, 5].map((at) =>
    parseInt(
      tokenColor(token)
        .getHexString()
        .slice(at - 1, at + 1),
      16,
    ),
  );
  const same = (point: number): boolean =>
    rgb.every((level, part) => Math.abs((data[4 * point + part] ?? 0) - level) <= SAME);
  return Array.from({ length: WIDTH * HEIGHT }, (_, point) => point)
    .filter(same)
    .map((point) => [
      (point % WIDTH) + 0.5 - WIDTH / 2,
      HEIGHT / 2 - Math.floor(point / WIDTH) - 0.5,
    ]);
}

/** Smooth edges, and no other effect. */
const SMOOTH = { ...PLAIN, edges: 'samples' } as const;

interface Stage {
  readonly renderer: WebGPURenderer;
  readonly scene: Scene;
  readonly camera: PerspectiveCamera;
  readonly picture: PicturePipeline;
}

function stageOf(renderer: WebGPURenderer, aspect: number): Stage {
  const scene = new Scene();
  scene.background = new Color(0, 0, 0);
  const camera = new PerspectiveCamera(60, aspect, 0.05, 6000);
  camera.position.set(0, 0, AWAY_M);
  const picture = new PicturePipeline(renderer, scene, camera, SMOOTH);
  return { renderer, scene, camera, picture };
}

async function draw({ camera, picture }: Stage, lens: (typeof LENSES)[0]): Promise<void> {
  await new Promise(requestAnimationFrame);
  picture.render(lens, (fovDeg) => {
    Object.assign(camera, { fov: fovDeg });
    camera.updateProjectionMatrix();
  });
}

/** Looks north at the overlays of a made-up moment, one after another. */
async function findArrows(
  renderer: WebGPURenderer,
  shape: AirframeShape,
  fields: readonly string[],
): Promise<readonly ArrowView[]> {
  renderer.setSize(WIDTH, HEIGHT, false);
  const stage = stageOf(renderer, WIDTH / HEIGHT);
  const history = new History(1000, fields.length, fields.indexOf('time'));
  const row = madeUpRow(fields);
  history.add(row);
  const palette = paletteFor(EXPOSURE, 4);
  const figure = new Figure(shape, { fields, slots: history.slots, loading: NO_LOADS }, palette);
  stage.scene.add(figure.group);
  const views: ArrowView[] = [];
  for (const lens of LENSES) {
    const { shown } = frameOf(lens.fovDeg, WIDTH / HEIGHT, straightness(lens.bend));
    const moment: Moment = {
      row,
      pose: POSE,
      history,
      loads: undefined,
      flightMs: 0,
      perPixel: (2 * shown) / HEIGHT,
    };
    for (const { name, overlay, token } of SOUGHT) {
      figure.show(new Set([overlay]), moment);
      await draw(stage, lens);
      await draw(stage, lens);
      views.push({ name, ...lens, points: painted(renderer.domElement, token) });
    }
  }
  return views;
}

/** Shows the overlays in `on` over the flight, and draws them and nothing else. */
async function time(renderer: WebGPURenderer, on: readonly OverlayName[]): Promise<OverlayCost> {
  const { playback, fields, shape, loading, loads } = await flown();
  const { history } = playback;
  const overlays = new Overlays(EXPOSURE, on);
  document.querySelector<HTMLButtonElement>('#overlays')?.click();
  overlays.begin(shape, { fields, slots: history.slots, loading });
  // As the instruments' bench has it: without a graphics card, filling a large picture keeps the
  // processor busy. What is timed here does not depend on how many points the picture has.
  renderer.setSize(480, 270, false);
  const { scene, camera } = stageOf(renderer, 16 / 9);
  scene.add(overlays.group);
  const [update, drawn, empty]: [number[], number[], number[]] = [[], [], []];
  for (let picture = 0; picture < PICTURES; picture += 1) {
    const nowMs = await new Promise(requestAnimationFrame);
    const flightMs = FROM_MS + picture * PICTURE_MS;
    const [pose, row] = [playback.poseAt(flightMs), history.before(flightMs)];
    if (pose === undefined || row === undefined) {
      throw new Error('the flight has no such moment');
    }
    const [north, east, down] = pose.position;
    camera.position.set(east, -down, -north + AWAY_M);
    const started = performance.now();
    overlays.frame(nowMs, {
      row,
      pose,
      history,
      loads: loads[picture],
      flightMs,
      perPixel: 0.001,
    });
    const updated = performance.now();
    // Every other picture is empty: the difference is what the overlays add.
    overlays.group.visible = picture % 2 === 0;
    renderer.render(scene, camera);
    const ended = performance.now();
    if (picture >= WARM_UP) {
      update.push(updated - started);
      (overlays.group.visible ? drawn : empty).push(ended - updated);
    }
  }
  return { update: summary(update), drawn: summary(drawn), empty: summary(empty) };
}

async function measure(): Promise<readonly ArrowView[] | OverlayCost> {
  const canvas = document.createElement('canvas');
  layOut();
  document.body.append(canvas);
  const renderer = await startRenderer(canvas, {
    forceWebGl2: true,
    quality: qualityOf(USUAL_TIER),
    timing: false,
  });
  renderer.toneMappingExposure = EXPOSURE;
  const query = new URLSearchParams(location.search);
  if (query.get('measure') === 'cost') {
    return time(renderer, overlaysCalled(query.get('overlays')));
  }
  const { shape, fields } = await flown();
  return findArrows(renderer, shape, fields);
}

answerWith(measure);
