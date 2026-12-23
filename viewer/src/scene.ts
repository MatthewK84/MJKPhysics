/** The scene: the outdoors, the vehicle, and a camera that follows it. */
import { PerspectiveCamera } from 'three/webgpu';
import type { Group, WebGPURenderer } from 'three/webgpu';

import { toRenderAttitude, toRenderPosition } from './frames.ts';
import type { NedVector } from './frames.ts';
import type { Pose } from './interpolate.ts';
import type { Daylight } from './light/presets.ts';
import { buildOutdoors, startRenderer } from './outdoors.ts';
import type { Outdoors } from './outdoors.ts';
import { sceneColor } from './tokens.ts';
import { buildVehicle } from './vehicle.ts';

/** From the vehicle to the camera, in meters: to the south, west and up, with the sky in view. */
const CAMERA_OFFSET: NedVector = [-2.6, -1.2, -0.75];
/** Sharper than this costs drawing time without looking better. */
const MAX_PIXEL_RATIO = 2;

/** Draws a flight on a canvas, with WebGPU, or with WebGL2 where the browser has no WebGPU. */
export class FlightScene {
  readonly #renderer: WebGPURenderer;
  readonly #canvas: HTMLCanvasElement;
  readonly #camera = new PerspectiveCamera(45, 1, 0.05, 6000);
  readonly #vehicle: Group;
  readonly #outdoors: Outdoors;

  private constructor(renderer: WebGPURenderer, canvas: HTMLCanvasElement, daylight: Daylight) {
    this.#renderer = renderer;
    this.#canvas = canvas;
    this.#vehicle = buildVehicle({
      frame: sceneColor('frame'),
      rotor: sceneColor('rotor'),
      nose: sceneColor('nose'),
    });
    this.#vehicle.visible = false;
    this.#outdoors = buildOutdoors(renderer, daylight);
    this.#outdoors.scene.add(this.#vehicle);
    this.#follow();
  }

  /** Starts the graphics. Fails if the browser has neither WebGPU nor WebGL2. */
  static async create(
    canvas: HTMLCanvasElement,
    daylight: Daylight,
    forceWebGL: boolean,
  ): Promise<FlightScene> {
    const renderer = await startRenderer(canvas, daylight, forceWebGL);
    return new FlightScene(renderer, canvas, daylight);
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
    this.#renderer.render(this.#outdoors.scene, this.#camera);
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
    this.#outdoors.sunlight.refit();
  }
}
