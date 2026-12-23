/** The scene: the outdoors, the vehicle, and a camera that follows it. */
import { PerspectiveCamera, Vector3 } from 'three/webgpu';
import type { Group, WebGPURenderer } from 'three/webgpu';

import { buildAirframe } from './airframe/build.ts';
import { spanM } from './airframe/shape.ts';
import type { AirframeShape } from './airframe/shape.ts';
import { toRenderAttitude, toRenderPosition } from './frames.ts';
import type { NedVector } from './frames.ts';
import type { Pose } from './interpolate.ts';
import type { Daylight } from './light/presets.ts';
import { buildOutdoors, startRenderer } from './outdoors.ts';
import type { Outdoors } from './outdoors.ts';
import { airframeColors } from './tokens.ts';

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
  #spanM = USUAL_SPAN_M;
  #vehicle: Group | undefined;

  private constructor(renderer: WebGPURenderer, canvas: HTMLCanvasElement, daylight: Daylight) {
    this.#renderer = renderer;
    this.#canvas = canvas;
    this.#outdoors = buildOutdoors(renderer, daylight);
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

  /**
   * Chooses what flies. It appears at the first pose; until then there is only ground. One page
   * flies one airframe, so a second call, for a flight flown again, changes nothing.
   */
  place(shape: AirframeShape): void {
    if (this.#vehicle !== undefined) {
      return;
    }
    this.#vehicle = buildAirframe(shape, airframeColors());
    this.#vehicle.visible = false;
    this.#spanM = spanM(shape);
    this.#outdoors.scene.add(this.#vehicle);
  }

  /** Puts the vehicle at `pose`, with the camera behind it. */
  show(pose: Pose): void {
    this.#place.set(...toRenderPosition(pose.position));
    if (this.#vehicle !== undefined) {
      this.#vehicle.position.copy(this.#place);
      this.#vehicle.quaternion.set(...toRenderAttitude(pose.attitude));
      this.#vehicle.visible = true;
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
