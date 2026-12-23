/** The scene: a ground grid, the vehicle, and a camera that follows it. */
import {
  Color,
  DirectionalLight,
  Fog,
  HemisphereLight,
  PerspectiveCamera,
  Scene,
  WebGPURenderer,
} from 'three/webgpu';
import type { Group } from 'three/webgpu';

import { toRenderAttitude, toRenderPosition } from './frames.ts';
import type { NedVector } from './frames.ts';
import { buildGround } from './ground.ts';
import type { Pose } from './interpolate.ts';
import { buildVehicle } from './vehicle.ts';

/** Distances from the camera at which the ground starts to fade and is gone, in meters. */
const FADE_FROM_M = 8;
const FADE_TO_M = 45;
/** From the vehicle to the camera: behind, to the right and above, in meters. */
const CAMERA_OFFSET: NedVector = [-2.4, 1, -1.5];
/** Sharper than this costs drawing time without looking better. */
const MAX_PIXEL_RATIO = 2;

/** The colors in tokens.css whose names start with `--scene-`. */
function sceneColor(name: string): Color {
  const value = getComputedStyle(document.documentElement).getPropertyValue(`--scene-${name}`);
  return new Color(value.trim());
}

function buildLights(): readonly [HemisphereLight, DirectionalLight] {
  const sky = new HemisphereLight(sceneColor('rotor'), sceneColor('grid'), 2);
  const sun = new DirectionalLight(sceneColor('rotor'), 3);
  sun.position.set(...toRenderPosition([-3, 4, -8]));
  return [sky, sun];
}

/** Draws a flight on a canvas, with WebGPU, or with WebGL2 where the browser has no WebGPU. */
export class FlightScene {
  readonly #renderer: WebGPURenderer;
  readonly #canvas: HTMLCanvasElement;
  readonly #scene = new Scene();
  readonly #camera = new PerspectiveCamera(45, 1, 0.05, 500);
  readonly #vehicle: Group;

  private constructor(renderer: WebGPURenderer, canvas: HTMLCanvasElement) {
    this.#renderer = renderer;
    this.#canvas = canvas;
    this.#vehicle = buildVehicle({
      frame: sceneColor('frame'),
      rotor: sceneColor('rotor'),
      nose: sceneColor('nose'),
    });
    this.#vehicle.visible = false;
    const background = sceneColor('background');
    this.#scene.background = background;
    this.#scene.fog = new Fog(background, FADE_FROM_M, FADE_TO_M);
    this.#scene.add(
      this.#vehicle,
      ...buildGround(sceneColor('grid'), sceneColor('axis')),
      ...buildLights(),
    );
    this.#follow();
  }

  /** Starts the graphics. Fails if the browser has neither WebGPU nor WebGL2. */
  static async create(canvas: HTMLCanvasElement, forceWebGL: boolean): Promise<FlightScene> {
    const renderer = new WebGPURenderer({ canvas, antialias: true, forceWebGL });
    await renderer.init();
    return new FlightScene(renderer, canvas);
  }

  /** The browser's graphics interface in use. */
  get graphics(): 'WebGPU' | 'WebGL2' {
    return 'isWebGPUBackend' in this.#renderer.backend ? 'WebGPU' : 'WebGL2';
  }

  /** Calls `frame` before every repaint of the screen, with the page's clock in milliseconds. */
  async start(frame: (timeMs: number) => void): Promise<void> {
    await this.#renderer.setAnimationLoop(frame);
  }

  /** Puts the vehicle at `pose`, with the camera behind it. Until then there is only ground. */
  show(pose: Pose): void {
    this.#vehicle.position.set(...toRenderPosition(pose.position));
    this.#vehicle.quaternion.set(...toRenderAttitude(pose.attitude));
    this.#vehicle.visible = true;
    this.#follow();
  }

  /** Draws the scene, at the canvas's size now. */
  draw(): void {
    this.#fit();
    this.#renderer.render(this.#scene, this.#camera);
  }

  #follow(): void {
    this.#camera.position.set(...toRenderPosition(CAMERA_OFFSET)).add(this.#vehicle.position);
    this.#camera.lookAt(this.#vehicle.position);
  }

  #fit(): void {
    const { clientWidth: width, clientHeight: height } = this.#canvas;
    const ratio = Math.min(devicePixelRatio, MAX_PIXEL_RATIO);
    const fits =
      this.#canvas.width === Math.floor(width * ratio) &&
      this.#canvas.height === Math.floor(height * ratio);
    if (fits || width === 0 || height === 0) {
      return;
    }
    this.#renderer.setPixelRatio(ratio);
    this.#renderer.setSize(width, height, false);
    this.#camera.aspect = width / height;
    this.#camera.updateProjectionMatrix();
  }
}
