/** The scene: the outdoors, the vehicle, and the cameras that watch it. */
import { PerspectiveCamera, Quaternion, Vector3 } from 'three/webgpu';
import type { Group, WebGPURenderer } from 'three/webgpu';

import type { Vehicle } from './airframe/build.ts';
import { spanM } from './airframe/shape.ts';
import type { AirframeShape } from './airframe/shape.ts';
import { mountOf } from './cameras/fpv.ts';
import type { Mounted } from './cameras/fpv.ts';
import { CameraInput } from './cameras/input.ts';
import { frameOf, straightness } from './cameras/lens.ts';
import type { CameraName } from './cameras/names.ts';
import { CameraRig } from './cameras/rig.ts';
import { NO_STEERING } from './cameras/view.ts';
import type { Subject, View } from './cameras/view.ts';
import { toRenderAttitude, toRenderPosition } from './frames.ts';
import type { NedVector } from './frames.ts';
import type { Pose } from './interpolate.ts';
import { exposure, withAperture, withShutter } from './light/camera.ts';
import type { CameraSettings, Shutter } from './light/camera.ts';
import { Outdoors, startRenderer, tilt } from './outdoors.ts';
import type { Graphics, PoseReader, Weather } from './outdoors.ts';
import { PicturePipeline } from './picture/pipeline.ts';
import { takenBy } from './picture/taken.ts';
import type { Taken } from './picture/taken.ts';
import { STILL_AIR } from './plants/flow.ts';
import { PassTimer } from './quality/pass-timer.ts';
import { Unfinished, doneOf } from './quality/unfinished.ts';
import type { PassTime } from './quality/pass-times.ts';
import { Stillness } from './quality/stillness.ts';
import type { Quality } from './quality/tiers.ts';
import { keyOf } from './replay/camera-path.ts';
import type { CameraPath, PathKey } from './replay/camera-path.ts';
import { buildLoose } from './scenery/loose.ts';
import type { LooseColors, LooseThings } from './scenery/loose.ts';
import { buildObstacles } from './scenery/obstacles.ts';
import type { ObstacleColors } from './scenery/obstacles.ts';
import type { SceneryShape } from './scenery/shape.ts';
import { Land, clearing } from './terrain/land.ts';
import type { Landscape, Rise } from './terrain/land.ts';

/** Until the engine says what flies, the cameras stand as for a vehicle of this span. */
const USUAL_SPAN_M = 0.76;
/** Nearer than this the usual vehicle is not drawn, in meters. A smaller one is drawn from nearer. */
const NEAR_M = 0.05;

/** The ground ends before this, in meters. */
const FAR_M = 60_000;
/** Pictures of the same moment until it looks its best, with edges smoothed over time and without. */
const PICTURES = { history: 40, others: 5 } as const;

/** The colors of what is around a flight. */
export type SceneryColors = ObstacleColors & LooseColors;

/** How a flight is looked at. */
export interface Look {
  readonly weather: Weather;
  /** How long the camera's shutter is open, in seconds, if not as usual. */
  readonly shutterS: number | undefined;
  /** The lens opening as an f-number, if not as usual. */
  readonly aperture: number | undefined;
  /** The distance the lens is focused on, in meters; what flies if there is none. */
  readonly focusM: number | undefined;
  /** How long the camera takes to read a picture, in seconds. */
  readonly readoutS: number;
  /** The camera to begin with. */
  readonly camera: CameraName;
  readonly mounted: Mounted;
  /** The picture's size in points, if it isn't to fit the page. */
  readonly size: PictureSize | undefined;
}

/** A picture's size, in points. */
export interface PictureSize {
  readonly width: number;
  readonly height: number;
}

/** Where the lens is focused when what flies is behind it, in meters. */
const FAR_FOCUS_M = 100;

/** How much there was to draw in a picture, in all of its passes together. */
export interface PictureLoad {
  readonly drawCalls: number;
  readonly triangles: number;
}

/** Draws a flight on a canvas, with WebGPU, or with WebGL2 where the browser has no WebGPU. */
export class FlightScene {
  readonly #renderer: WebGPURenderer;
  readonly #canvas: HTMLCanvasElement;
  readonly #camera = new PerspectiveCamera(45, 1, NEAR_M, FAR_M);
  readonly #outdoors: Outdoors;
  readonly #look: Pick<Look, 'readoutS' | 'shutterS' | 'aperture' | 'focusM'>;
  readonly #input: CameraInput;
  readonly #rig: CameraRig;
  readonly #picture: PicturePipeline;
  readonly #quality: Quality;
  readonly #size: PictureSize | undefined;
  /** The share of its points across and down that a picture has. */
  #share = 1;
  /** The size of the pictures of a film, while there is one. */
  #filmed: PictureSize | undefined;
  readonly #timer: PassTimer | undefined;
  readonly #stillness: Stillness;
  #shutter: Shutter = { openS: 0, readoutS: 0 };
  #subject: Subject = {
    place: new Vector3(),
    timeS: 0,
    attitude: new Quaternion(),
    spanM: USUAL_SPAN_M,
    mount: new Vector3(),
    groundM: (north, east) => this.#outdoors.ground.land.heightM(north, east),
  };
  #vehicle: Vehicle | undefined;
  #loose: LooseThings | undefined;
  /** What flies, once it is known. */
  #shape: AirframeShape | undefined;
  #rise: Rise = { north: 0, east: 0 };
  /** When the picture before was shown, in milliseconds; none before the first pose. */
  #shownMs: number | undefined;
  /** The moment of the flight that is shown, in seconds. */
  #timeS = 0;
  /** The moment of the picture before. */
  #drawnS = 0;
  #load: PictureLoad = { drawCalls: 0, triangles: 0 };
  #settings: CameraSettings = { aperture: 8, shutterS: 0.002, iso: 100 };

  private constructor(
    renderer: WebGPURenderer,
    canvas: HTMLCanvasElement,
    look: Look,
    { quality, timing }: Graphics,
  ) {
    const { weather, camera, mounted, size } = look;
    this.#quality = quality;
    this.#size = size;
    this.#timer = timing ? PassTimer.attach(renderer) : undefined;
    this.#stillness = new Stillness(
      quality.edges === 'history' ? PICTURES.history : PICTURES.others,
    );
    this.#look = look;
    this.#renderer = renderer;
    this.#canvas = canvas;
    this.#outdoors = new Outdoors(renderer, quality);
    this.weather(weather);
    this.#input = new CameraInput(canvas);
    const moment = { subject: this.#subject, steering: NO_STEERING, dtS: 0, aspect: 1 };
    this.#rig = new CameraRig(camera, mounted, moment);
    this.#picture = new PicturePipeline(renderer, this.#outdoors.scene, this.#camera, quality);
  }

  /** Starts the graphics. Fails if the browser has neither WebGPU nor WebGL2. */
  static async create(
    canvas: HTMLCanvasElement,
    look: Look,
    graphics: Graphics,
  ): Promise<FlightScene> {
    const renderer = await startRenderer(canvas, graphics);
    return new FlightScene(renderer, canvas, look, graphics);
  }

  /** The browser's graphics interface in use. */
  get graphics(): 'WebGPU' | 'WebGL2' {
    return 'isWebGPUBackend' in this.#renderer.backend ? 'WebGPU' : 'WebGL2';
  }

  /**
   * What each part of a picture took of the graphics card since the last call, on average. None if the
   * graphics were not started for it, or the browser can't tell.
   */
  takePassTimes(): readonly PassTime[] | undefined {
    return this.#timer?.take();
  }

  /** The size of the picture as it is drawn, in points. */
  get pictureSize(): PictureSize {
    const { width, height } = this.#canvas;
    return { width, height };
  }

  /** What the graphics card was given for the last picture. */
  get load(): PictureLoad {
    return this.#load;
  }

  /** Loads what the scene is drawn without at first: the photos of the ground. */
  async detail(): Promise<void> {
    await this.#outdoors.ground.detail();
    this.#stillness.stir();
  }

  /** Points across for each point of the page, if none are left out. */
  get fullRatio(): number {
    return Math.min(devicePixelRatio, this.#quality.maxPixelRatio);
  }

  /** Draws only this share of the points across and down, unless the picture has a size of its own. */
  thin(share: number): void {
    this.#share = share;
  }

  /** Draws pictures of `size` for a film from now on, or of the page's size again. */
  film(size: PictureSize | undefined): void {
    this.#filmed = size;
  }

  /** Has the next picture be drawn even if it will look as the one before. */
  stir(): void {
    this.#stillness.stir();
  }

  get canvas(): HTMLCanvasElement {
    return this.#canvas;
  }

  /** Changes the light and the air to those of `weather`, and sets the camera for it. */
  weather(weather: Weather): void {
    const usual = this.#outdoors.show(weather);
    const { readoutS, shutterS, aperture } = this.#look;
    const timed = shutterS === undefined ? usual : withShutter(usual, shutterS);
    const settings = aperture === undefined ? timed : withAperture(timed, aperture);
    this.#settings = settings;
    this.#shutter = { openS: settings.shutterS, readoutS };
    this.#renderer.toneMappingExposure = exposure(settings);
    this.#stillness.stir();
  }

  /** The picture's brightness, 1 being full, for each kcd/m². */
  get exposure(): number {
    return this.#renderer.toneMappingExposure;
  }

  /** The camera in use. */
  get camera(): CameraName {
    return this.#rig.name;
  }

  /**
   * Calls `frame` before every repaint of the screen, with the page's clock in milliseconds, unless the
   * graphics card has not kept up. If the browser takes the graphics away, it calls `lost` with the reason.
   */
  async start(frame: (timeMs: number) => void, lost: (reason: string) => void): Promise<void> {
    const three = this.#renderer.onDeviceLost.bind(this.#renderer);
    this.#renderer.onDeviceLost = (info): void => {
      three(info);
      lost(info.message);
    };
    const unfinished = new Unfinished(doneOf(this.#renderer.backend));
    await this.#renderer.setAnimationLoop((timeMs: number) => {
      if (!unfinished.isFull) {
        frame(timeMs);
        unfinished.add();
      }
    });
  }

  /** Watches a vehicle of `shape` and its load, before they are there to draw. */
  expect(shape: AirframeShape, { ropeM = 0 }: SceneryShape): void {
    const wide = Math.max(spanM(shape), ropeM);
    this.#shape = shape;
    this.#subject = { ...this.#subject, spanM: wide, mount: mountOf(shape) };
    this.#camera.near = NEAR_M * Math.min(this.#subject.spanM / USUAL_SPAN_M, 1);
    this.#reshape();
    this.#shownMs = undefined;
  }

  /** Puts `vehicle` in the scene. It appears at the next pose; until then there is only ground. */
  place(vehicle: Vehicle): void {
    this.#vehicle = vehicle;
    this.#vehicle.group.visible = false;
    this.#outdoors.scene.add(vehicle.group);
    this.#stillness.stir();
  }

  /** Puts what is around a flight of `shape` in the scene: obstacles, and what moves on its own. */
  furnish(shape: AirframeShape, scenery: SceneryShape, colors: SceneryColors): void {
    const { scene, markers } = this.#outdoors;
    const { rise, terrain, wind = STILL_AIR } = scenery;
    tilt(markers, rise);
    markers.visible = terrain === undefined;
    const land = terrain === undefined ? clearing(rise) : new Land(terrain);
    this.#outdoors.lay(land, terrain === undefined, wind);
    this.#rise = rise;
    this.#loose = buildLoose(shape, scenery, colors, this.#subject.groundM);
    scene.add(buildObstacles(scenery, colors), this.#loose.group);
    this.#stillness.stir();
  }

  /** Has `hills` around a flight over even ground. */
  surround(hills: Landscape): void {
    this.#outdoors.lay(clearing(this.#rise, hills), true);
    this.#stillness.stir();
  }

  /** Puts `group` in the scene: drawings that are no part of the world. */
  annotate(group: Group): void {
    this.#outdoors.scene.add(group);
  }

  /** Where the camera is, in the engine's axes. */
  get ear(): NedVector {
    const { x, y, z } = this.#rig.view.position;
    return [-z, x, -y];
  }

  /** The height of a point of the page, 1 m in front of the middle of the camera's lens. */
  get perPixel(): number {
    const { bend, fovDeg } = this.#rig.view;
    const k = straightness(Math.min(Math.max(bend, 0), 1));
    return (2 * frameOf(fovDeg, this.#camera.aspect, k).shown) / this.#canvas.clientHeight;
  }

  /** What is on the screen now, as a key of a camera's path; none before the flight. */
  get key(): PathKey | undefined {
    const { timeS } = this.#subject;
    return this.#shownMs === undefined ? undefined : keyOf(timeS, this.#rig.view, this.#subject);
  }

  /** Has the camera called `path` follow this one. */
  lay(path: CameraPath): void {
    this.#rig.path.lay(path);
  }

  /** Looks through the camera called `name` from now on. */
  choose(name: CameraName): void {
    this.#rig.choose(name, matchMedia('(prefers-reduced-motion: reduce)').matches);
  }

  /**
   * Puts the vehicle at `pose`, and moves the cameras on to `timeMs` on the page's clock. `poseAt` tells
   * where the vehicle was before.
   */
  show(pose: Pose, timeMs: number, poseAt: PoseReader): void {
    const place = new Vector3(...toRenderPosition(pose.position));
    const attitude = new Quaternion(...toRenderAttitude(pose.attitude));
    this.#subject = { ...this.#subject, place, attitude, timeS: pose.timeS };
    if (this.#shape !== undefined) {
      this.#outdoors.move(this.#shape, pose, poseAt);
    }
    if (this.#vehicle !== undefined) {
      const { group, turn, deflect, holdBattery } = this.#vehicle;
      group.position.copy(place);
      group.quaternion.copy(attitude);
      group.visible = true;
      turn(pose.rotors, this.#shutter);
      deflect(pose.surfaces);
      holdBattery(pose.loose.parts.at(-1) === undefined);
    }
    this.#loose?.show(pose.loose);
    this.#fit();
    // A film's clock can be ahead of the page's when it ends.
    const dtS = Math.max(timeMs - (this.#shownMs ?? timeMs), 0) / 1000;
    const steering = this.#input.take();
    const moment = { subject: this.#subject, steering, dtS, aspect: this.#camera.aspect };
    if (this.#shownMs === undefined) {
      this.#rig.restart(moment);
    } else {
      this.#rig.step(moment);
    }
    this.#shownMs = timeMs;
    this.#timeS = pose.timeS;
  }

  /**
   * Draws the scene, at the canvas's size now, unless it would look as before: while a flight stands still, the
   * graphics card can rest. `marks` are numbers that change when the drawings do that are no part of the world.
   */
  draw(marks: readonly number[]): void {
    this.#fit();
    const { view } = this.#rig;
    const { width, height, clientHeight } = this.#canvas;
    const seen = [...view.position.toArray(), ...view.attitude.toArray(), view.fovDeg, view.bend];
    const isStill = this.#stillness.isStill([
      this.#timeS,
      width,
      height,
      clientHeight,
      ...seen,
      ...marks,
    ]);
    // What a picture takes can only be measured while there are pictures.
    if (isStill && this.#timer === undefined) {
      return;
    }
    this.#camera.position.copy(view.position);
    this.#camera.quaternion.copy(view.attitude);
    const widen = (fovDeg: number): void => {
      this.#widen(fovDeg);
      this.#outdoors.look(this.#camera);
    };
    this.#picture.render(view, widen, this.#taken(view));
    this.#drawnS = this.#timeS;
    // three.js begins to count again before the next picture, drawn or not.
    const { drawCalls, triangles } = this.#renderer.info.render;
    this.#load = { drawCalls, triangles };
  }

  /** How the picture of `view` is taken, with the lens focused on what flies. */
  #taken({ position, attitude, fovDeg }: View): Taken {
    const ahead = new Vector3(0, 0, -1).applyQuaternion(attitude);
    const away = this.#subject.place.clone().sub(position).dot(ahead);
    const focusM = this.#look.focusM ?? (away > 0 ? away : FAR_FOCUS_M);
    const isTiny = this.#rig.name === 'fpv';
    return takenBy({ ...this.#settings, focusM }, { fovDeg, isTiny }, this.#timeS - this.#drawnS);
  }

  /** Has the camera see `fovDeg` from bottom to top. */
  #widen(fovDeg: number): void {
    if (this.#camera.fov !== fovDeg) {
      this.#camera.fov = fovDeg;
      this.#reshape();
    }
  }

  /** Works out what the camera sees after its shape changes, and fits the shadows to it. */
  #reshape(): void {
    this.#camera.updateProjectionMatrix();
    this.#outdoors.sunlight.refit();
  }

  /** The size of the picture on the page, and how many points are drawn for each of the page's. */
  #wanted(): PictureSize & { readonly ratio: number } {
    const size = this.#filmed ?? this.#size;
    if (size !== undefined) {
      return { ...size, ratio: 1 };
    }
    const { clientWidth: width, clientHeight: height } = this.#canvas;
    return { width, height, ratio: this.fullRatio * this.#share };
  }

  #fit(): void {
    const { width, height, ratio } = this.#wanted();
    const fits =
      this.#canvas.width === Math.floor(width * ratio) &&
      this.#canvas.height === Math.floor(height * ratio);
    if (fits || width === 0 || height === 0) {
      return;
    }
    this.#renderer.setPixelRatio(ratio);
    this.#renderer.setSize(width, height, false);
    this.#camera.aspect = width / height;
    this.#reshape();
  }
}
