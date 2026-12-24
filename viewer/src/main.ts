/**
 * The viewer's entry point: flies one scenario in a worker and draws it.
 *
 * The worker flies by its own clock, so a slow frame here delays nothing there, and nothing drawn
 * can change the flight. Only a pilot can, through the commands that the page sends.
 */
import './styles/tokens.css';
import './styles/shell.css';

import { loadAirframe } from './airframe/load.ts';
import type { AirframeShape } from './airframe/shape.ts';
import { cameraOfKey } from './cameras/names.ts';
import type { CameraName } from './cameras/names.ts';
import { FrameRateMeter } from './frame-rate.ts';
import { poseLayout, readPose } from './interpolate.ts';
import type { PoseLayout } from './interpolate.ts';
import { withShutter } from './light/camera.ts';
import { daylightCalled } from './light/presets.ts';
import type { Daylight } from './light/presets.ts';
import { readOptions } from './options.ts';
import type { Options } from './options.ts';
import { isFilledIn } from './page.ts';
import type {
  EndedMessage,
  FlyMessage,
  PageMessage,
  StateMessage,
  WorkerMessage,
} from './physics/messages.ts';
import type { Recording } from './physics/recording.ts';
import { Cockpit } from './pilot/cockpit.ts';
import { Playback } from './playback.ts';
import { FlightScene } from './scene.ts';
import { Strip } from './strip.ts';
import { airframeColors } from './tokens.ts';

/** One flight at a time, from the worker to the screen. */
class Viewer {
  readonly #flight: FlyMessage;
  readonly #scene: FlightScene;
  readonly #strip: Strip;
  readonly #cockpit: Cockpit;
  readonly #rate = new FrameRateMeter();
  #worker: Worker | undefined;
  #playback = new Playback();
  #layout: PoseLayout | undefined;
  /** One page flies one airframe, so a flight flown again has its vehicle already. */
  #hasVehicle = false;
  #replaying = false;

  constructor(flight: FlyMessage, scene: FlightScene, strip: Strip) {
    this.#flight = flight;
    this.#scene = scene;
    this.#strip = strip;
    this.#cockpit = new Cockpit(flight.scenario, {
      command: (command): void => {
        this.#tell({ kind: 'command', command });
      },
      end: (): void => {
        this.#tell({ kind: 'end' });
      },
      replay: (recording): void => {
        this.fly(recording);
      },
      cameraHasLetters: (): boolean => scene.camera === 'free',
    });
  }

  /** Flies the scenario from its start in a new worker, as `replay` has it if that is given. */
  fly(replay?: Recording): void {
    this.#worker?.terminate();
    this.#playback = new Playback();
    this.#replaying = replay !== undefined;
    this.#strip.loading();
    this.#cockpit.loading(this.#replaying);
    const worker = new Worker(new URL('./physics/worker.ts', import.meta.url), { type: 'module' });
    worker.addEventListener('message', (event: MessageEvent<WorkerMessage>) => {
      this.#receive(event.data);
    });
    worker.addEventListener('error', (event) => {
      this.#fail(event.message || 'The physics worker could not be loaded.');
    });
    this.#worker = worker;
    this.#tell(replay === undefined ? this.#flight : { ...this.#flight, replay });
  }

  /** Draws the flight as it is at `timeMs` on the page's clock. */
  draw(timeMs: number): void {
    const pose = this.#playback.at(performance.timeOrigin + timeMs);
    if (pose !== undefined) {
      this.#scene.show(pose, timeMs);
      this.#strip.showTime(pose.timeS);
    }
    this.#cockpit.frame(timeMs);
    this.#scene.draw();
    const rate = this.#rate.frame(timeMs);
    if (rate !== undefined) {
      this.#strip.showRate(rate);
    }
  }

  #receive(message: WorkerMessage): void {
    switch (message.kind) {
      case 'ready':
        this.#layout = poseLayout(message.fields);
        this.#strip.flying();
        this.#cockpit.flying(this.#replaying);
        this.#place(message.airframe).catch((error: unknown) => {
          this.#stop(error instanceof Error ? error.message : String(error));
        });
        break;
      case 'state':
        this.#receiveState(message);
        break;
      case 'paused':
        this.#strip.paused();
        this.#cockpit.loading(false);
        break;
      case 'ended':
        this.#end(message);
        break;
      case 'failed':
        this.#fail(message.reason);
        break;
    }
  }

  #end({ fingerprint, piloted }: EndedMessage): void {
    this.#strip.ended(fingerprint);
    try {
      this.#cockpit.ended(fingerprint, piloted);
    } catch (error) {
      this.#fail(error instanceof Error ? error.message : String(error));
    }
  }

  #fail(reason: string): void {
    this.#strip.failed(reason);
    this.#cockpit.failed();
  }

  #tell(message: PageMessage): void {
    this.#worker?.postMessage(message);
  }

  /** Puts the vehicle in the scene. A model takes a moment to arrive; the flight does not wait. */
  async #place(shape: AirframeShape): Promise<void> {
    if (this.#hasVehicle) {
      return;
    }
    this.#hasVehicle = true;
    this.#scene.expect(shape);
    this.#scene.place(await loadAirframe(shape, airframeColors()));
  }

  /** Ends the flight because of `reason`. */
  #stop(reason: string): void {
    this.#worker?.terminate();
    this.#fail(reason);
  }

  #receiveState({ state, startedMs }: StateMessage): void {
    if (this.#layout !== undefined) {
      this.#playback.receive(readPose(state, this.#layout), startedMs);
    }
  }
}

function sceneCanvas(): HTMLCanvasElement {
  const canvas = document.querySelector<HTMLCanvasElement>('#scene');
  if (canvas === null) {
    throw new Error('index.html has no canvas #scene');
  }
  return canvas;
}

/** The daylight that the options name, for a camera with their shutter time. */
function daylightFor({ light, shutterS }: Options): Daylight {
  const daylight = daylightCalled(light);
  return shutterS === undefined
    ? daylight
    : { ...daylight, camera: withShutter(daylight.camera, shutterS) };
}

/** Lets the menu and the keys 1 to 5 change from the camera called `first`. */
function offerCameras(scene: FlightScene, strip: Strip, first: CameraName): void {
  const choose = (name: CameraName): void => {
    scene.choose(name);
    strip.showCamera(name);
  };
  strip.showCamera(first);
  strip.onCamera(choose);
  addEventListener('keydown', (event) => {
    const { key, ctrlKey, metaKey, altKey } = event;
    const name = cameraOfKey(key);
    if (name !== undefined && !ctrlKey && !metaKey && !altKey && !isFilledIn(event)) {
      choose(name);
    }
  });
}

/** Reads what the address asks for, starts the graphics, then the flight. */
async function start(strip: Strip): Promise<void> {
  const options = readOptions(location.search);
  const { scenario, readoutS, forceWebGl2, pauseAtS, camera, mounted } = options;
  strip.showScenario(scenario);
  const look = { daylight: daylightFor(options), readoutS, camera, mounted };
  const scene = await FlightScene.create(sceneCanvas(), look, forceWebGl2);
  strip.showGraphics(scene.graphics);
  offerCameras(scene, strip, camera);
  const flight: FlyMessage = {
    kind: 'fly',
    scenario,
    ...(pauseAtS === undefined ? {} : { pauseAtS }),
  };
  const viewer = new Viewer(flight, scene, strip);
  strip.onAgain(() => {
    viewer.fly();
  });
  viewer.fly();
  await scene.start((timeMs) => {
    viewer.draw(timeMs);
  });
}

const strip = new Strip();
strip.loading();
strip.onRetry(() => {
  location.reload();
});
start(strip).catch((error: unknown) => {
  const reason = error instanceof Error ? error.message : String(error);
  strip.failed(`The page could not start: ${reason}`);
});
