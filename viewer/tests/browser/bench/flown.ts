/** The page's own markup and a real flight to show in it, for the benches that time its parts. */
import page from '../../../index.html?raw';
import '../../../src/styles/tokens.css';
import '../../../src/styles/shell.css';
import type { AirframeShape } from '../../../src/airframe/shape.ts';
import { loadEngine } from '../../../src/engine.ts';
import type { Flight } from '../../../src/engine.ts';
import type { Loads, LoadingShape } from '../../../src/loading/loads.ts';
import { builtInFiles } from '../../../src/physics/library.ts';
import { LiveFlight } from '../../../src/physics/live-flight.ts';
import { airframeText, scenarioText } from '../../../src/physics/scenario-files.ts';
import { Playback } from '../../../src/playback.ts';
import type { PictureCost } from './results.ts';

const SCENARIO = 'square';
/** A full window of ten seconds from the first picture on, and as long again. */
export const FROM_MS = 10_000;
export const PICTURES = 600;
export const PICTURE_MS = 1000 / 60;

/** A flight as the page has it. */
export interface Flown {
  readonly playback: Playback;
  readonly fields: readonly string[];
  readonly shape: AirframeShape;
  readonly loading: LoadingShape;
  /** What the rotors carry in each picture. */
  readonly loads: readonly Loads[];
}

/** Puts the page's markup beside the result. */
export function layOut(): void {
  const { body } = new DOMParser().parseFromString(page, 'text/html');
  const parts = [...body.children].filter(({ tagName }) => tagName !== 'SCRIPT');
  document.body.append(...parts);
}

/** Flies the scenario for as long as the pictures take. */
export async function flown(): Promise<Flown> {
  const engine = await loadEngine();
  const files = builtInFiles();
  const scenario = scenarioText(files, SCENARIO);
  const airframe = airframeText(files, SCENARIO, engine.airframeFile(scenario));
  const fields = [...engine.fields, ...engine.telemetryFields];
  const playback = new Playback({ fields, lengthMs: 60_000 });
  const loads: Loads[] = [];
  const flight = new LiveFlight({
    start: (): Flight => engine.start(scenario, airframe),
    nowMs: (): number => performance.now(),
    send: (message): void => {
      if (message.kind === 'state') {
        playback.receive(message);
        loads.push(...(message.loads === undefined ? [] : [message.loads.loads]));
      }
    },
  });
  flight.step(FROM_MS);
  flight.sendLoads(true);
  for (let picture = 0; picture < PICTURES; picture += 1) {
    flight.step(Math.ceil(PICTURE_MS));
  }
  const shape = engine.airframeShape(scenario, airframe);
  return { playback, fields, shape, loading: engine.loadingShape, loads };
}

/** The mean and the extremes of what pictures took. */
export function summary(costs: readonly number[]): PictureCost {
  const sorted = [...costs].sort((one, other) => one - other);
  return {
    pictures: costs.length,
    meanMs: costs.reduce((sum, cost) => sum + cost, 0) / costs.length,
    nearlyAllMs: sorted[Math.floor(0.99 * costs.length)] ?? Number.NaN,
    worstMs: sorted.at(-1) ?? Number.NaN,
  };
}

/** Writes the answer of `measure` as JSON in `#result`. */
export function answerWith(measure: () => Promise<unknown>): void {
  const result = document.querySelector('#result');
  measure()
    .then((answer) => result?.replaceChildren(JSON.stringify(answer)))
    .catch((error: unknown) => result?.replaceChildren(JSON.stringify({ error: String(error) })));
}
