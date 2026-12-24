/**
 * Times the instruments and plots for instruments.spec.ts (#40).
 *
 * They are the page's own, in its own markup, and show a real flight. Only the scene is not drawn:
 * without a graphics card, drawing it keeps the whole processor busy, and the time taken would say
 * how long the page waited. The answer is JSON in `#result`.
 */
import page from '../../../index.html?raw';
import '../../../src/styles/tokens.css';
import '../../../src/styles/shell.css';
import { loadEngine } from '../../../src/engine.ts';
import type { Flight } from '../../../src/engine.ts';
import { Instruments } from '../../../src/instruments.ts';
import { builtInFiles } from '../../../src/physics/library.ts';
import { LiveFlight } from '../../../src/physics/live-flight.ts';
import { airframeText, scenarioText } from '../../../src/physics/scenario-files.ts';
import { Playback } from '../../../src/playback.ts';
import type { InstrumentCost } from './results.ts';

const SCENARIO = 'square';
/** A full window of ten seconds from the first picture on, and as long again. */
const FROM_MS = 10_000;
const PICTURES = 600;
const PICTURE_MS = 1000 / 60;

/** Puts the page's markup beside the result. */
function layOut(): void {
  const { body } = new DOMParser().parseFromString(page, 'text/html');
  const parts = [...body.children].filter(({ tagName }) => tagName !== 'SCRIPT');
  document.body.append(...parts);
}

/** Flies the scenario and shows it, a picture at a time. */
async function measure(): Promise<InstrumentCost> {
  layOut();
  const engine = await loadEngine();
  const files = builtInFiles();
  const scenario = scenarioText(files, SCENARIO);
  const airframe = airframeText(files, engine.airframeFile(scenario));
  const fields = [...engine.fields, ...engine.telemetryFields];
  const playback = new Playback({ fields, lengthMs: 60_000 });
  const flight = new LiveFlight({
    start: (): Flight => engine.start(scenario, airframe),
    nowMs: (): number => performance.now(),
    send: (message): void => {
      if (message.kind === 'state') {
        playback.receive(message);
      }
    },
  });
  flight.step(FROM_MS + PICTURES * PICTURE_MS);
  const instruments = new Instruments(true);
  instruments.begin(engine.airframeShape(scenario, airframe), fields);
  const costs: number[] = [];
  for (let picture = 0; picture < PICTURES; picture += 1) {
    const nowMs = await new Promise(requestAnimationFrame);
    const started = performance.now();
    instruments.frame(nowMs, playback.history, FROM_MS + picture * PICTURE_MS);
    costs.push(performance.now() - started);
  }
  const total = costs.reduce((sum, cost) => sum + cost, 0);
  costs.sort((one, other) => one - other);
  return {
    pictures: PICTURES,
    meanMs: total / PICTURES,
    nearlyAllMs: costs[Math.floor(0.99 * PICTURES)] ?? Number.NaN,
    worstMs: costs.at(-1) ?? Number.NaN,
    plots: document.querySelectorAll('.plot canvas').length,
  };
}

const result = document.querySelector('#result');
measure()
  .then((answer) => result?.replaceChildren(JSON.stringify(answer)))
  .catch((error: unknown) => result?.replaceChildren(JSON.stringify({ error: String(error) })));
