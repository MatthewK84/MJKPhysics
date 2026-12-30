/**
 * The physics worker: flies one scenario by the clock, away from the page's drawing.
 *
 * It takes the engine's 1 ms steps as the clock makes them due, and sends the state after each
 * update. How promptly it runs changes when a state is seen, never the state itself.
 */
import { loadEngine } from '../engine.ts';
import type { Engine, Flight } from '../engine.ts';
import { HILLS } from '../terrain/hills.ts';
import { builtInFiles, terrainAddresses } from './library.ts';
import { LiveFlight } from './live-flight.ts';
import type { FlyMessage, PageMessage, WorkerMessage } from './messages.ts';
import { UPDATE_MS } from './pacer.ts';
import {
  airframeText,
  scenarioText,
  scenariosByAircraft,
  terrainAddress,
  terrainCalled,
} from './scenario-files.ts';
import type { Files } from './scenario-files.ts';
import type { RecordedFlight } from '../replay/run-log.ts';

function send(message: WorkerMessage): void {
  self.postMessage(message, { transfer: message.kind === 'state' ? [message.rows.buffer] : [] });
}

/** Milliseconds since 1970, to a fraction of one. */
function nowMs(): number {
  return performance.timeOrigin + performance.now();
}

/** The contents of the file at `address`. */
async function contents(address: string): Promise<Uint8Array> {
  const response = await fetch(new URL(address, import.meta.url));
  if (!response.ok) {
    throw new Error(`${address} answered ${String(response.status)}`);
  }
  return new Uint8Array(await response.arrayBuffer());
}

/** Loads the hills around a flight over even ground, and tells the page. */
async function sendHills(engine: Engine): Promise<void> {
  try {
    const bytes = await contents(terrainAddresses()[HILLS.file] ?? HILLS.file);
    send({ kind: 'hills', hills: engine.landscape(bytes, HILLS.startM) });
  } catch (error) {
    const missing = error instanceof Error ? error.message : String(error);
    send({ kind: 'hills', hills: { missing } });
  }
}

/** What it takes to start a flight. */
interface FlightFiles {
  readonly scenario: string;
  readonly airframe: string;
  readonly terrain: Uint8Array | undefined;
}

/** The files of a flight that was saved. A log has all of them but the terrain. */
async function savedFiles(saved: RecordedFlight): Promise<FlightFiles> {
  const { scenarioText: scenario, airframeText: airframe, terrainFile } = saved;
  const terrain =
    terrainFile === undefined
      ? undefined
      : await contents(terrainCalled(terrainAddresses(), terrainFile));
  return { scenario, airframe, terrain };
}

/** The files of the scenario called `name`, one of the page's. */
async function ownFiles(engine: Engine, files: Files, name: string): Promise<FlightFiles> {
  const scenario = scenarioText(files, name);
  const airframe = airframeText(files, name, engine.airframeFile(scenario));
  const file = engine.terrainFile(scenario);
  const terrain =
    file === undefined ? undefined : await contents(terrainAddress(terrainAddresses(), name, file));
  return { scenario, airframe, terrain };
}

/** Starts what the page asks for, and tells the page what will fly. */
async function fly(message: FlyMessage): Promise<LiveFlight> {
  const { scenario: name, seed, pauseAtS, loads, recorded } = message;
  const engine = await loadEngine();
  const files = builtInFiles();
  send({ kind: 'library', library: scenariosByAircraft(files, engine) });
  const { scenario, airframe, terrain } =
    recorded === undefined ? await ownFiles(engine, files, name) : await savedFiles(recorded);
  const start = (): Flight =>
    engine.start(scenario, airframe, recorded?.seed ?? seed, terrain, recorded?.designText);
  const scenery = engine.scenery(scenario, airframe, terrain);
  const first = start();
  send({
    kind: 'ready',
    fields: [...engine.fields, ...engine.telemetryFields],
    lengthMs: recorded?.ticks ?? first.length(),
    seed: first.seed(),
    airframe: engine.airframeShape(scenario, airframe, terrain),
    scenery,
    loading: engine.loadingShape,
  });
  first.dispose();
  const live = new LiveFlight({ start, nowMs, send, loads: loads === true, recorded });
  if (pauseAtS === undefined) {
    live.resume();
  } else {
    live.step(Math.round(pauseAtS * 1000));
  }
  if (scenery.terrain === undefined) {
    // The flight does not wait for them. `sendHills` reports what goes wrong itself.
    void sendHills(engine);
  }
  return live;
}

/** Has `live` do what the page asks for. */
function obey(live: LiveFlight, message: Exclude<PageMessage, FlyMessage>): void {
  switch (message.kind) {
    case 'pause':
      live.pause();
      break;
    case 'resume':
      live.resume();
      break;
    case 'step':
      live.step(message.ticks);
      break;
    case 'speed':
      live.setSpeed(message.speed);
      break;
    case 'seek':
      live.seek(message.tick);
      break;
    case 'command':
      live.command(message.command);
      break;
    case 'loads':
      live.sendLoads(message.wanted);
      break;
    case 'end':
      live.end();
      break;
  }
}

/** Answers the page: one flight for each worker. After a failure there is none. */
function listen(): void {
  let live: LiveFlight | undefined;
  const fail = (error: unknown): void => {
    live = undefined;
    send({ kind: 'failed', reason: error instanceof Error ? error.message : String(error) });
  };
  const guarded = (action: (flight: LiveFlight) => void): void => {
    try {
      if (live !== undefined) {
        action(live);
      }
    } catch (error) {
      fail(error);
    }
  };
  self.addEventListener('message', ({ data }: MessageEvent<PageMessage>) => {
    if (data.kind === 'fly') {
      fly(data).then((started) => {
        live = started;
      }, fail);
      return;
    }
    guarded((flight) => {
      obey(flight, data);
    });
  });
  setInterval(() => {
    guarded((flight) => {
      flight.update();
    });
  }, UPDATE_MS);
}

listen();
