/**
 * The physics worker: flies one scenario by the clock, away from the page's drawing.
 *
 * It takes the engine's 1 ms steps as the clock makes them due, and sends the state after each
 * update. How promptly it runs changes when a state is seen, never the state itself.
 */
import { loadEngine } from '../engine.ts';
import type { Flight } from '../engine.ts';
import { builtInFiles } from './library.ts';
import { LiveFlight } from './live-flight.ts';
import type { FlyMessage, PageMessage, WorkerMessage } from './messages.ts';
import { UPDATE_MS } from './pacer.ts';
import { airframeText, scenarioText, scenariosByAircraft } from './scenario-files.ts';

function send(message: WorkerMessage): void {
  self.postMessage(message, { transfer: message.kind === 'state' ? [message.rows.buffer] : [] });
}

/** Milliseconds since 1970, to a fraction of one. */
function nowMs(): number {
  return performance.timeOrigin + performance.now();
}

/** Starts what the page asks for, and tells the page what will fly. */
async function fly({ scenario: name, seed, pauseAtS }: FlyMessage): Promise<LiveFlight> {
  const engine = await loadEngine();
  const files = builtInFiles();
  send({ kind: 'library', library: scenariosByAircraft(files, engine) });
  const scenario = scenarioText(files, name);
  const airframe = airframeText(files, name, engine.airframeFile(scenario));
  const start = (): Flight => engine.start(scenario, airframe, seed);
  const first = start();
  send({
    kind: 'ready',
    fields: [...engine.fields, ...engine.telemetryFields],
    lengthMs: first.length(),
    seed: first.seed(),
    airframe: engine.airframeShape(scenario, airframe),
    scenery: engine.scenery(scenario, airframe),
  });
  first.dispose();
  const live = new LiveFlight({ start, nowMs, send });
  if (pauseAtS === undefined) {
    live.resume();
  } else {
    live.step(Math.round(pauseAtS * 1000));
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
