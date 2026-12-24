/**
 * The physics worker: flies one scenario in real time, away from the page's drawing.
 *
 * It takes the engine's 1 ms steps as the clock makes them due, and sends the state after each
 * update. How promptly it runs changes when a state is seen, never the state itself.
 */
import { loadEngine } from '../engine.ts';
import type { Engine, Flight, PilotCommand } from '../engine.ts';
import { builtInFiles } from './library.ts';
import type { FlyMessage, PageMessage, WorkerMessage } from './messages.ts';
import { Pacer, UPDATE_MS } from './pacer.ts';
import { Recorder, Replayer } from './recording.ts';
import type { Recording } from './recording.ts';
import { airframeText, scenarioText } from './scenario-files.ts';

function send(message: WorkerMessage, transfer: Transferable[] = []): void {
  self.postMessage(message, { transfer });
}

function sendFailure(error: unknown): void {
  send({ kind: 'failed', reason: error instanceof Error ? error.message : String(error) });
}

/** Milliseconds since 1970, to a fraction of one. */
function nowMs(): number {
  return performance.timeOrigin + performance.now();
}

function sendState(flight: Flight, startedMs: number): void {
  const state = new Float64Array(flight.state());
  send({ kind: 'state', state, startedMs }, [state.buffer]);
}

/** Flies to `timeS` at once and stops there, or at the scenario's end if that comes first. */
function flyTo(flight: Flight, timeS: number): void {
  const flown = flight.step(Math.round(timeS * 1000));
  sendState(flight, nowMs() - flown);
  if (flight.finished()) {
    send({ kind: 'ended', fingerprint: flight.stateHash() });
  } else {
    send({ kind: 'paused' });
  }
}

/** Starts the scenario called `name`, and tells the page what will fly. */
function startFlight(engine: Engine, name: string): Flight {
  const files = builtInFiles();
  const scenario = scenarioText(files, name);
  const airframe = airframeText(files, engine.airframeFile(scenario));
  const flight = engine.start(scenario, airframe);
  send({
    kind: 'ready',
    fields: engine.fields,
    airframe: engine.airframeShape(scenario, airframe),
  });
  return flight;
}

/** A flight kept to the clock: its scenario's mission, a pilot's or a recording's. */
class LiveFlight {
  readonly #flight: Flight;
  readonly #pacer = new Pacer(nowMs());
  readonly #recorder = new Recorder();
  readonly #replayer: Replayer | undefined;
  #timer: ReturnType<typeof setInterval> | undefined;
  #tick = 0;

  constructor(flight: Flight, replay: Recording | undefined) {
    this.#flight = flight;
    this.#replayer = replay === undefined ? undefined : new Replayer(replay);
  }

  /** Flies to the end by the clock. */
  start(): void {
    sendState(this.#flight, this.#pacer.startedMs);
    this.#timer = setInterval(() => {
      this.#guarded(() => {
        this.#update();
      });
    }, UPDATE_MS);
  }

  /** Hands the vehicle to the pilot. A command that comes after the end does nothing. */
  command(command: PilotCommand): void {
    if (this.#timer === undefined) {
      return;
    }
    this.#guarded(() => {
      this.#flight.command(command);
      this.#recorder.record(this.#tick, command);
    });
  }

  /** Ends the flight where it is, and reports it. */
  end(): void {
    if (this.#timer === undefined) {
      return;
    }
    this.#stop();
    const { commands } = this.#recorder;
    const fingerprint = this.#flight.stateHash();
    if (commands.length === 0) {
      send({ kind: 'ended', fingerprint });
      return;
    }
    const recording = { commands, ticks: this.#tick };
    const touchdownMS = this.#flight.touchdownSpeed();
    const piloted = { recording, log: this.#flight.runLog(), touchdownMS };
    send({ kind: 'ended', fingerprint, piloted });
  }

  /** Flies the steps that are due. */
  #update(): void {
    const steps = this.#pacer.due(nowMs());
    if (steps === 0) {
      return;
    }
    if (this.#replayer === undefined) {
      this.#tick += this.#flight.step(steps);
    } else {
      this.#replayer.step(this.#flight, steps);
    }
    sendState(this.#flight, this.#pacer.startedMs);
    if (this.#flight.finished() || this.#replayer?.finished === true) {
      this.end();
    }
  }

  #stop(): void {
    clearInterval(this.#timer);
    this.#timer = undefined;
  }

  /** Does `action`; if it fails, the flight is over. */
  #guarded(action: () => void): void {
    try {
      action();
    } catch (error) {
      this.#stop();
      sendFailure(error);
    }
  }
}

/** Starts what the page asks for. None is returned for a flight that only shows a moment. */
async function fly({ scenario, pauseAtS, replay }: FlyMessage): Promise<LiveFlight | undefined> {
  const engine = await loadEngine();
  const flight = startFlight(engine, scenario);
  if (pauseAtS !== undefined) {
    flyTo(flight, pauseAtS);
    return undefined;
  }
  const live = new LiveFlight(flight, replay);
  live.start();
  return live;
}

/** Answers the page: one flight for each worker. */
function listen(): void {
  let live: LiveFlight | undefined;
  self.addEventListener('message', ({ data }: MessageEvent<PageMessage>) => {
    switch (data.kind) {
      case 'fly':
        fly(data).then((started) => {
          live = started;
        }, sendFailure);
        break;
      case 'command':
        live?.command(data.command);
        break;
      case 'end':
        live?.end();
        break;
    }
  });
}

listen();
