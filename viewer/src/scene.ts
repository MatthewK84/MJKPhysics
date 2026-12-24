/** The scene: the outdoors, the vehicle, and a camera that follows it. */
import { PerspectiveCamera, Vector3 } from 'three/webgpu';
import type { WebGPURenderer } from 'three/webgpu';

import type { Vehicle } from './airframe/build.ts';
import { toRenderAttitude, toRenderPosition } from './frames.ts';
import type { NedVector } from './frames.ts';
import type { Pose } from './interpolate.ts';
import type { Shutter } from './light/camera.ts';
import type { Daylight } from './light/presets.ts';
import { buildOutdoors, startRenderer } from './outdoors.ts';
import type { Outdoors } from './outdoors.ts';

/**
 * From the vehicle to the camera, in spans of the vehicle: to the south, west and up, with the sky
 * in view. A large and a small vehicle look equally big.
 */
const CAMERA_OFFSET: NedVector = [-2.5, -1.15, -0.8];
/** Until the engine says what flies, the camera stands as for a vehicle of this span. */
const USUAL_SPAN_M = 0.76;
/** Sharper than this costs drawing time without looking better. */
const MAX_PIXEL_RATIO = 2;

/** Draws a flight on a canvas, with WebGPU, or with WebGL2 where the browser has no WebGPU. */
export class FlightScene {
  readonly #renderer: WebGPURenderer;
  readonly #canvas: HTMLCanvasElement;
  readonly #camera = new PerspectiveCamera(45, 1, 0.05, 6000);
  readonly #outdoors: Outdoors;
  /** Where the vehicle is, and how far across. */
  readonly #place = new Vector3();
  readonly #shutter: Shutter;
  #spanM = USUAL_SPAN_M;
  #vehicle: Vehicle | undefined;

  private constructor(
    renderer: WebGPURenderer,
    canvas: HTMLCanvasElement,
    daylight: Daylight,
    readoutS: number,
  ) {
    this.#shutter = { openS: daylight.camera.shutterS, readoutS };
    this.#renderer = renderer;
    this.#canvas = canvas;
    this.#outdoors = buildOutdoors(renderer, daylight);
    this.#follow();
  }

  /**
   * Starts the graphics, seen by a camera that takes `readoutS` to read a picture. Fails if the
   * browser has neither WebGPU nor WebGL2.
   */
  static async create(
    canvas: HTMLCanvasElement,
    daylight: Daylight,
    readoutS: number,
    forceWebGL: boolean,
  ): Promise<FlightScene> {
    const renderer = await startRenderer(canvas, daylight, forceWebGL);
    return new FlightScene(renderer, canvas, daylight, readoutS);
  }

  /** The browser's graphics interface in use. */
  get graphics(): 'WebGPU' | 'WebGL2' {
    return 'isWebGPUBackend' in this.#renderer.backend ? 'WebGPU' : 'WebGL2';
  }

  /** Calls `frame` before every repaint of the screen, with the page's clock in milliseconds. */
  async start(frame: (timeMs: number) => void): Promise<void> {
    await this.#renderer.setAnimationLoop(frame);
  }

  /**
   * Chooses what flies: `vehicle`, drawn around its center of mass and `acrossM` across. It appears
   * at the next pose; until then there is only ground.
   */
  place(vehicle: Vehicle, acrossM: number): void {
    this.#vehicle = vehicle;
    this.#vehicle.group.visible = false;
    this.#spanM = acrossM;
    this.#outdoors.scene.add(vehicle.group);
  }

  /** Puts the vehicle at `pose`, with the camera behind it. */
  show(pose: Pose): void {
    this.#place.set(...toRenderPosition(pose.position));
    if (this.#vehicle !== undefined) {
      const { group, turn } = this.#vehicle;
      group.position.copy(this.#place);
      group.quaternion.set(...toRenderAttitude(pose.attitude));
      group.visible = true;
      turn(pose.rotors, this.#shutter);
    }
    this.#follow();
  }

  /** Draws the scene, at the canvas's size now. */
  draw(): void {
    this.#fit();
    this.#renderer.render(this.#outdoors.scene, this.#camera);
  }

  #follow(): void {
    this.#camera.position
      .set(...toRenderPosition(CAMERA_OFFSET))
      .multiplyScalar(this.#spanM)
      .add(this.#place);
    this.#camera.lookAt(this.#place);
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
