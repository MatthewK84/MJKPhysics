/**
 * The viewer's entry point: flies one scenario in a worker and draws it.
 *
 * The worker flies by its own clock, so a slow frame here delays nothing there, and nothing drawn
 * can change the flight. Only a pilot can, through the commands that the page sends.
 */
import './styles/fonts.css';
import './styles/tokens.css';
import './styles/shell.css';

import { addressOfOpened, addressWithWeather, addressWithout } from './address.ts';
import { loadAirframe } from './airframe/load.ts';
import { hasWings } from './airframe/shape.ts';
import type { AirframeShape } from './airframe/shape.ts';
import { cameraOfKey } from './cameras/names.ts';
import type { CameraName } from './cameras/names.ts';
import { Chooser } from './chooser.ts';
import { Instruments } from './instruments.ts';
import { fontsLoaded } from './fonts.ts';
import { FrameRateMeter } from './frame-rate.ts';
import { clock } from './light/time-of-day.ts';
import { readOptions } from './options.ts';
import type { Options } from './options.ts';
import type { Weather } from './outdoors.ts';
import { Overlays } from './overlays.ts';
import { isWrittenIn } from './page.ts';
import type {
  EndedMessage,
  FlyMessage,
  HillsMessage,
  PageMessage,
  ReadyMessage,
  StateMessage,
  WorkerMessage,
} from './physics/messages.ts';
import { offerEffects, offerWeathers, openWithButtons } from './picture-list.ts';
import { Cockpit } from './pilot/cockpit.ts';
import { Playback } from './playback.ts';
import { without } from './picture/names.ts';
import { DrawingTimes } from './quality/drawing-times.ts';
import { keeperOf, lowering, offerQuality } from './quality/automatic.ts';
import { chosenTier, ownStore } from './quality/choice.ts';
import type { Keeper } from './quality/keeper.ts';
import { repaintIntervals } from './quality/keeper.ts';
import { qualityOf } from './quality/tiers.ts';
import type { PathKey } from './replay/camera-path.ts';
import type { Format, PictureSize } from './replay/encoder.ts';
import { exportVideo } from './replay/export.ts';
import type { Order } from './replay/export.ts';
import { Film } from './replay/film.ts';
import type { FilmActions } from './replay/film.ts';
import { keepFlight, keptFlight } from './replay/kept.ts';
import { readRunLog, shortened } from './replay/run-log.ts';
import { FlightScene } from './scene.ts';
import type { SceneryShape } from './scenery/shape.ts';
import { SilenceMeter } from './silence.ts';
import { Sound } from './sound/sound.ts';
import { Strip } from './strip.ts';
import { TimeControls } from './time/controls.ts';
import { airframeColors, sceneryColors } from './tokens.ts';

/** What shows a flight. */
interface Parts {
  readonly scene: FlightScene;
  readonly strip: Strip;
  readonly chooser: Chooser;
  readonly instruments: Instruments;
  readonly overlays: Overlays;
  /** None unless the address asks for them. */
  readonly times: DrawingTimes | undefined;
  /** None if every point has to be drawn. */
  readonly keeper: Keeper | undefined;
  /** Called if this computer can't draw so much. `isEarly` if a flight may still begin again unnoticed. */
  readonly tooMuch: (isEarly: boolean) => void;
}

/** So long after the page opened, a flight may begin again with another quality, in milliseconds. */
const EARLY_MS = 30_000;

/** So long before a film's first picture the cameras come to rest, in milliseconds of the page's clock. */
const SETTLE_MS = 10_000;

/** Who waits for a flight's end. */
interface Waiting {
  readonly ended: (fingerprint: string) => void;
  readonly failed: (reason: Error) => void;
}

/** One flight at a time, from the worker to the screen. */
class Viewer {
  readonly #flight: FlyMessage;
  readonly #scene: FlightScene;
  readonly #strip: Strip;
  readonly #chooser: Chooser;
  readonly #cockpit: Cockpit;
  readonly #time: TimeControls;
  readonly #instruments: Instruments;
  readonly #overlays: Overlays;
  readonly #times: DrawingTimes | undefined;
  readonly #keeper: Keeper | undefined;
  readonly #tooMuch: Parts['tooMuch'];
  readonly #rate = new FrameRateMeter();
  readonly #silence = new SilenceMeter();
  readonly #sound = new Sound();
  #worker: Worker | undefined;
  /** None until the worker says what flies. */
  #playback: Playback | undefined;
  /** What to do with the hills, once a flight waits for them. */
  #hills: ((hills: HillsMessage['hills']) => void) | undefined;
  /** One page flies one airframe, so a flight flown again has its vehicle already. */
  #hasVehicle = false;
  /** The worker sends the loads of the rotors and the wing. */
  #hearsLoads = false;
  /** The seed that the flight has. */
  #seed = 0n;
  /** The fingerprint that the flight ends with, once it is known. */
  #final: string | undefined;
  #waiting: Waiting | undefined;
  /** The photos and hills have come, or will not. */
  #detailed: Promise<void> = Promise.resolve();
  /** The pictures belong to a film. */
  #isFilmed = false;

  constructor(flight: FlyMessage, parts: Parts) {
    const { scene, strip, chooser, instruments, overlays, times } = parts;
    this.#flight = flight;
    this.#scene = scene;
    this.#strip = strip;
    this.#chooser = chooser;
    this.#instruments = instruments;
    this.#overlays = overlays;
    this.#times = times;
    this.#keeper = parts.keeper;
    this.#tooMuch = parts.tooMuch;
    scene.annotate(overlays.group);
    this.#cockpit = new Cockpit(flight.scenario, {
      command: (command): void => {
        this.#final = undefined;
        this.#tell({ kind: 'command', command });
      },
      end: (): void => {
        this.#tell({ kind: 'end' });
      },
      replay: (): void => {
        this.seek(0);
        this.#tell({ kind: 'resume' });
      },
      cameraHasLetters: (): boolean => scene.camera === 'free',
    });
    this.#time = this.#timeControls();
  }

  /** Flies the scenario from its start, in a new worker. */
  fly(): void {
    this.#worker?.terminate();
    this.#playback = undefined;
    this.#final = undefined;
    this.#silence.heard(performance.now(), false);
    this.#strip.loading();
    this.#cockpit.loading();
    this.#time.show('absent');
    const worker = new Worker(new URL('./physics/worker.ts', import.meta.url), { type: 'module' });
    worker.addEventListener('message', (event: MessageEvent<WorkerMessage>) => {
      this.#receive(event.data);
    });
    worker.addEventListener('error', (event) => {
      this.#fail(event.message || 'The physics worker could not be loaded.');
    });
    this.#worker = worker;
    this.#hearsLoads = this.#overlays.needsLoads;
    this.#tell({ ...this.#flight, loads: this.#hearsLoads });
  }

  /** Draws the flight as it is at `timeMs` on the page's clock. */
  draw(timeMs: number): void {
    if (this.#isFilmed) {
      return;
    }
    const started = performance.now();
    this.#askForLoads();
    if (this.#playback !== undefined) {
      const flightMs = this.#playback.timeAt(performance.timeOrigin + timeMs);
      this.#keepUp(timeMs, flightMs);
      this.#show(this.#playback, flightMs, timeMs);
    }
    this.#cockpit.frame(timeMs);
    const { flownMs = 0, loadsHeard = 0 } = this.#playback ?? {};
    this.#scene.draw([this.#overlays.changes, flownMs, loadsHeard]);
    const rate = this.#rate.frame(timeMs);
    this.#times?.frame(performance.now() - started, rate);
    if (rate !== undefined) {
      this.#strip.showRate(rate);
    }
    const ageMs = this.#silence.frame(timeMs);
    if (ageMs !== undefined) {
      this.#strip.stale(ageMs);
    }
  }

  /** Draws as many points as the graphics card manages, and says so if it manages none. */
  #keepUp(timeMs: number, flightMs: number): void {
    if (this.#keeper?.frame(timeMs, flightMs) === true) {
      this.#tooMuch(!this.#cockpit.isPiloted && timeMs < EARLY_MS);
    }
  }

  /** Has the worker send the loads while an overlay shows them. They take it a millisecond each time. */
  #askForLoads(): void {
    const wanted = this.#overlays.needsLoads;
    if (wanted !== this.#hearsLoads) {
      this.#hearsLoads = wanted;
      this.#tell({ kind: 'loads', wanted });
    }
  }

  /**
   * Films all of the flight in pictures of `format`, flying what is left of it first. The page's own clock
   * waits meanwhile, and the flight stands afterward where it was before.
   */
  async film(format: Format, order: Omit<Order, 'format'>): Promise<Blob> {
    const playback = this.#playback;
    if (playback === undefined || this.#cockpit.isPiloted) {
      throw new Error('End the flight first: a film needs all of it.');
    }
    const wasMs = playback.timeAt(performance.timeOrigin + performance.now());
    const fingerprint = await this.#flownOut(playback);
    await this.#detailed;
    const beginsMs = performance.now() + SETTLE_MS;
    const { scenario } = this.#flight;
    this.#isFilmed = true;
    this.#scene.film(format);
    try {
      const stage = {
        canvas: this.#scene.canvas,
        lengthMs: playback.flownMs,
        tags: { TITLE: scenario, SEED: String(this.#seed), FINGERPRINT: fingerprint },
        draw: (flightMs: number, filmMs: number): void => {
          this.#show(playback, flightMs, beginsMs + filmMs);
          this.#scene.stir();
          this.#scene.draw([]);
        },
      };
      return await exportVideo(stage, { ...order, format });
    } finally {
      this.#scene.film(undefined);
      this.#isFilmed = false;
      this.seek(wasMs);
    }
  }

  /** Has the worker fly to the end at once if it has not yet, and gives the fingerprint there. */
  async #flownOut({ lengthMs }: Playback): Promise<string> {
    if (this.#final !== undefined) {
      return this.#final;
    }
    return new Promise((ended, failed) => {
      this.#waiting = { ended, failed };
      this.#tell({ kind: 'step', ticks: lengthMs });
    });
  }

  /** Shows the moment `flightMs` in a picture whose clock is at `pictureMs`. */
  #show(playback: Playback, flightMs: number, pictureMs: number): void {
    const pose = playback.poseAt(flightMs);
    if (pose === undefined) {
      return;
    }
    const { flownMs, lengthMs, history } = playback;
    const nowMs = performance.now();
    this.#scene.show(pose, pictureMs, (timeS) => playback.poseAt(1000 * timeS));
    this.#sound.frame({ pose, ear: this.#scene.ear, rate: playback.speed });
    this.#strip.showTime(pose.timeS);
    this.#time.showMoment({ timeMs: flightMs, flownMs, lengthMs });
    this.#instruments.frame(nowMs, history, flightMs);
    const row = history.before(flightMs);
    if (row !== undefined) {
      const { perPixel } = this.#scene;
      const loads = playback.loadsAt(flightMs);
      this.#overlays.frame(nowMs, { row, pose, history, loads, flightMs, perPixel });
    }
  }

  #timeControls(): TimeControls {
    return new TimeControls({
      pause: (): void => {
        this.#tell({ kind: 'pause' });
      },
      resume: (): void => {
        this.#tell({ kind: 'resume' });
      },
      step: (ticks): void => {
        this.#tell({ kind: 'step', ticks });
      },
      setSpeed: (speed): void => {
        this.#tell({ kind: 'speed', speed });
      },
      look: (timeMs): void => {
        this.#look(timeMs);
      },
      seek: (timeMs): void => {
        this.seek(timeMs);
      },
    });
  }

  /** Shows the moment `timeMs` from what was seen before, while the flight waits. */
  #look(timeMs: number): void {
    if (this.#playback?.running === true) {
      this.#tell({ kind: 'pause' });
    }
    this.#playback?.seek(timeMs);
  }

  /** Has the flight itself go back or forth to `timeMs`, and stand still there. */
  seek(timeMs: number): void {
    const tick = this.#playback?.seek(timeMs);
    if (tick !== undefined) {
      this.#cockpit.sought();
      this.#tell({ kind: 'seek', tick });
    }
  }

  #receive(message: WorkerMessage): void {
    switch (message.kind) {
      case 'library':
        this.#chooser.offer(message.library);
        break;
      case 'ready':
        this.#begin(message);
        break;
      case 'hills':
        this.#hills?.(message.hills);
        break;
      case 'state':
        this.#receiveState(message);
        break;
      case 'ended':
        this.#end(message);
        break;
      case 'failed':
        this.#fail(message.reason);
        break;
    }
  }

  #begin(message: ReadyMessage): void {
    const { airframe, fields, scenery, seed } = message;
    this.#chooser.flying({ scenario: this.#flight.scenario, seed });
    this.#seed = seed;
    this.#playback = new Playback(message);
    this.#instruments.begin(airframe, fields);
    const { slots } = this.#playback.history;
    this.#overlays.begin(airframe, { fields, slots, loading: message.loading });
    this.#cockpit.flying(!hasWings(airframe));
    if (this.#flight.recorded !== undefined) {
      this.#final = this.#flight.recorded.fingerprint;
      this.#cockpit.opened(this.#final);
    }
    this.#sound.begin(airframe);
    this.#tell({ kind: 'speed', speed: this.#time.speed });
    this.#place(airframe, scenery).catch((error: unknown) => {
      this.stop(error instanceof Error ? error.message : String(error));
    });
  }

  #end({ fingerprint, piloted }: EndedMessage): void {
    this.#strip.ended(fingerprint);
    this.#final = fingerprint;
    this.#waiting?.ended(fingerprint);
    this.#waiting = undefined;
    this.#time.show('ended');
    try {
      this.#cockpit.ended(fingerprint, piloted);
    } catch (error) {
      this.#fail(error instanceof Error ? error.message : String(error));
    }
  }

  #fail(reason: string): void {
    this.#silence.heard(performance.now(), false);
    this.#strip.failed(reason);
    this.#waiting?.failed(new Error(reason));
    this.#waiting = undefined;
    this.#cockpit.failed();
    this.#time.show('absent');
  }

  #tell(message: PageMessage): void {
    this.#worker?.postMessage(message);
  }

  /** Puts the vehicle in the scene. A model takes a moment to arrive; the flight does not wait. */
  async #place(shape: AirframeShape, scenery: SceneryShape): Promise<void> {
    if (this.#hasVehicle) {
      return;
    }
    this.#hasVehicle = true;
    this.#scene.expect(shape, scenery);
    this.#scene.furnish(shape, scenery, sceneryColors());
    // The first picture does not wait for the photos and the hills either.
    this.#detailed = this.#detail(scenery.terrain === undefined).catch((error: unknown) => {
      this.#strip.showDetail(error instanceof Error ? error.message : String(error));
    });
    this.#scene.place(await loadAirframe(shape, airframeColors()));
  }

  async #detail(isEven: boolean): Promise<void> {
    const hills = isEven ? this.#hillsCome() : Promise.resolve();
    await Promise.all([this.#scene.detail(), hills]);
    this.#strip.showDetail();
    this.#keeper?.begin();
  }

  /** Puts the hills around the flight when they come. Fails if they can't be loaded. */
  async #hillsCome(): Promise<void> {
    const hills = await new Promise<HillsMessage['hills']>((resolve) => {
      this.#hills = resolve;
    });
    if ('missing' in hills) {
      throw new Error(hills.missing);
    }
    this.#scene.surround(hills);
  }

  /** Ends the flight because of `reason`. */
  stop(reason: string): void {
    this.#worker?.terminate();
    this.#fail(reason);
  }

  #receiveState(message: StateMessage): void {
    this.#playback?.receive(message);
    const running = message.clock.speed > 0;
    this.#silence.heard(performance.now(), running);
    if (running) {
      this.#strip.flying();
    } else {
      this.#strip.paused();
    }
    this.#time.show(running ? 'running' : 'paused');
    this.#cockpit.atFront(!running && message.clock.flightMs === message.flownMs);
  }
}

function sceneCanvas(): HTMLCanvasElement {
  const canvas = document.querySelector<HTMLCanvasElement>('#scene');
  if (canvas === null) {
    throw new Error('index.html has no canvas #scene');
  }
  return canvas;
}

/** Lets the page change the weather, which its address then has as well. */
function offerWeather(scene: FlightScene, overlays: Overlays, first: Weather): void {
  offerWeathers(first, (weather) => {
    scene.weather(weather);
    overlays.expose(scene.exposure);
    const shown = { ...weather, light: clock(weather.hour) };
    history.replaceState(null, '', addressWithWeather(location.href, shown));
  });
}

/** Lets the menu and the keys 1 to 6 change from the camera called `first`. */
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
    if (name !== undefined && !ctrlKey && !metaKey && !altKey && !isWrittenIn(event)) {
      choose(name);
    }
  });
}

/** The size that the address asks for, if it does. */
type Size = PictureSize | undefined;

/** Lets the page open a saved flight, and lay a camera's path through this one. */
function offerFilm(scene: FlightScene, viewer: Viewer, scenario: string, size: Size): void {
  // A path belongs to the flight, whether it was opened from a file or from the menu.
  const actions: FilmActions = {
    open: (text): void => {
      readRunLog(text);
      keepFlight(shortened(text));
      location.assign(addressOfOpened(location.href));
    },
    view: (): PathKey | undefined => scene.key,
    lay: (path): void => {
      scene.lay(path);
    },
    film: async (format, order): Promise<Blob> => viewer.film(format, order),
    seek: (timeS): void => {
      viewer.seek(1000 * timeS);
    },
  };
  new Film(scenario.split('/').at(-1) ?? scenario, actions, size).begin();
}

/** What the worker is to fly. */
function flightOf(
  { seed, pauseAtS }: Options,
  scenario: string,
  recorded: FlyMessage['recorded'] | undefined,
): FlyMessage {
  return {
    kind: 'fly',
    scenario,
    ...(seed === undefined ? {} : { seed }),
    ...(pauseAtS === undefined ? {} : { pauseAtS }),
    ...(recorded === undefined ? {} : { recorded }),
  };
}

/** Reads what the address asks for, starts the graphics, then the flight. */
async function start(strip: Strip): Promise<void> {
  const options = readOptions(location.search);
  const { camera, weather, timing } = options;
  const tier = options.tier ?? chosenTier(ownStore(), Date.now());
  const repaints = repaintIntervals();
  const recorded = options.opened ? readRunLog(keptFlight()) : undefined;
  const scenario = recorded?.scenario ?? options.scenario;
  const chooser = new Chooser(options.opened);
  chooser.begin(scenario);
  const [whole, { left, forceWebGl2 }] = [qualityOf(tier), options];
  const graphics = { forceWebGl2, quality: without(whole, left), timing };
  const scene = await FlightScene.create(sceneCanvas(), options, graphics);
  strip.showGraphics(scene.graphics);
  offerCameras(scene, strip, camera);
  offerQuality(strip, options.tier, tier);
  offerEffects(whole, left, (chosen) => {
    location.assign(addressWithout(location.href, chosen));
  });
  await fontsLoaded();
  const instruments = new Instruments(options.instruments);
  const overlays = new Overlays(scene.exposure, options.overlays);
  offerWeather(scene, overlays, weather);
  const times = timing ? new DrawingTimes(scene) : undefined;
  const keeper = keeperOf(scene, options, await repaints);
  const viewer = new Viewer(flightOf(options, scenario, recorded), {
    scene,
    strip,
    chooser,
    instruments,
    overlays,
    times,
    keeper,
    tooMuch: lowering(options.tier, tier),
  });
  offerFilm(scene, viewer, scenario, options.size);
  openWithButtons();
  strip.onAgain(() => {
    viewer.fly();
  });
  viewer.fly();
  await scene.start(
    (timeMs) => {
      viewer.draw(timeMs);
    },
    (reason) => {
      viewer.stop(`The browser stopped the graphics: ${reason}`);
    },
  );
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
