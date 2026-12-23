/**
 * The viewer's entry point: flies one scenario in a worker and draws it.
 *
 * The page only listens. The worker flies by its own clock, so a slow frame here delays nothing
 * there, and nothing drawn can change the flight.
 */
import './styles/tokens.css';
import './styles/shell.css';

import { FrameRateMeter } from './frame-rate.ts';
import { poseLayout, readPose } from './interpolate.ts';
import type { PoseLayout } from './interpolate.ts';
import { readOptions } from './options.ts';
import type { FlyMessage, StateMessage, WorkerMessage } from './physics/messages.ts';
import { Playback } from './playback.ts';
import { FlightScene } from './scene.ts';
import { Strip } from './strip.ts';

/** One flight at a time, from the worker to the screen. */
class Viewer {
  readonly #scenario: string;
  readonly #scene: FlightScene;
  readonly #strip: Strip;
  readonly #rate = new FrameRateMeter();
  #worker: Worker | undefined;
  #playback = new Playback();
  #layout: PoseLayout | undefined;

  constructor(scenario: string, scene: FlightScene, strip: Strip) {
    this.#scenario = scenario;
    this.#scene = scene;
    this.#strip = strip;
  }

  /** Flies the scenario from its start, in a new worker. */
  fly(): void {
    this.#worker?.terminate();
    this.#playback = new Playback();
    this.#strip.loading();
    const worker = new Worker(new URL('./physics/worker.ts', import.meta.url), { type: 'module' });
    worker.addEventListener('message', (event: MessageEvent<WorkerMessage>) => {
      this.#receive(event.data);
    });
    worker.addEventListener('error', (event) => {
      this.#strip.failed(event.message || 'The physics worker could not be loaded.');
    });
    const message: FlyMessage = { kind: 'fly', scenario: this.#scenario };
    worker.postMessage(message);
    this.#worker = worker;
  }

  /** Draws the flight as it is at `timeMs` on the page's clock. */
  draw(timeMs: number): void {
    const pose = this.#playback.at(performance.timeOrigin + timeMs);
    if (pose !== undefined) {
      this.#scene.show(pose);
      this.#strip.showTime(pose.timeS);
    }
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
        break;
      case 'state':
        this.#receiveState(message);
        break;
      case 'ended':
        this.#strip.ended(message.fingerprint);
        break;
      case 'failed':
        this.#strip.failed(message.reason);
        break;
    }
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

/** Starts the graphics, then the flight. */
async function start(strip: Strip, scenario: string, forceWebGl2: boolean): Promise<void> {
  const scene = await FlightScene.create(sceneCanvas(), forceWebGl2);
  strip.showGraphics(scene.graphics);
  const viewer = new Viewer(scenario, scene, strip);
  strip.onAgain(() => {
    viewer.fly();
  });
  viewer.fly();
  await scene.start((timeMs) => {
    viewer.draw(timeMs);
  });
}

const options = readOptions(location.search);
const strip = new Strip(options.scenario);
strip.loading();
strip.onRetry(() => {
  location.reload();
});
start(strip, options.scenario, options.forceWebGl2).catch((error: unknown) => {
  const reason = error instanceof Error ? error.message : String(error);
  strip.failed(`The page could not start drawing: ${reason}`);
});
