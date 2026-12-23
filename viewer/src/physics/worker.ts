/**
 * The physics worker: flies one scenario in real time, away from the page's drawing.
 *
 * It takes the engine's 1 ms steps as the clock makes them due, and sends the state after each
 * update. How promptly it runs changes when a state is seen, never the state itself.
 */
import { loadEngine } from '../engine.ts';
import type { Engine, Flight } from '../engine.ts';
import { builtInFiles } from './library.ts';
import type { FlyMessage, WorkerMessage } from './messages.ts';
import { Pacer, UPDATE_MS } from './pacer.ts';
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

/** Flies the steps that are due. Returns true when the flight is over. */
function update(flight: Flight, pacer: Pacer): boolean {
  const steps = pacer.due(nowMs());
  if (steps === 0) {
    return false;
  }
  flight.step(steps);
  sendState(flight, pacer.startedMs);
  if (!flight.finished()) {
    return false;
  }
  send({ kind: 'ended', fingerprint: flight.stateHash() });
  return true;
}

function startFlight(engine: Engine, name: string): Flight {
  const files = builtInFiles();
  const scenario = scenarioText(files, name);
  return engine.start(scenario, airframeText(files, engine.airframeFile(scenario)));
}

/** Flies the scenario called `name` to its end. */
async function fly(name: string): Promise<void> {
  const engine = await loadEngine();
  const flight = startFlight(engine, name);
  send({ kind: 'ready', fields: engine.fields });
  const pacer = new Pacer(nowMs());
  sendState(flight, pacer.startedMs);
  const timer = setInterval(() => {
    try {
      if (update(flight, pacer)) {
        clearInterval(timer);
      }
    } catch (error) {
      clearInterval(timer);
      sendFailure(error);
    }
  }, UPDATE_MS);
}

self.addEventListener('message', (event: MessageEvent<FlyMessage>) => {
  fly(event.data.scenario).catch(sendFailure);
});
