/**
 * Times the instruments and plots for instruments.spec.ts (#40).
 *
 * They are the page's own, in its own markup, and show a real flight. Only the scene is not drawn:
 * without a graphics card, drawing it keeps the whole processor busy, and the time taken would say
 * how long the page waited. The answer is JSON in `#result`.
 */
import { Instruments } from '../../../src/instruments.ts';
import { FROM_MS, PICTURES, PICTURE_MS, answerWith, flown, layOut, summary } from './flown.ts';
import type { InstrumentCost } from './results.ts';

/** Shows the flight, a picture at a time. */
async function measure(): Promise<InstrumentCost> {
  layOut();
  const { playback, fields, shape } = await flown();
  const instruments = new Instruments(true);
  instruments.begin(shape, fields);
  const costs: number[] = [];
  for (let picture = 0; picture < PICTURES; picture += 1) {
    const nowMs = await new Promise(requestAnimationFrame);
    const started = performance.now();
    instruments.frame(nowMs, playback.history, FROM_MS + picture * PICTURE_MS);
    costs.push(performance.now() - started);
  }
  return { ...summary(costs), plots: document.querySelectorAll('.plot canvas').length };
}

answerWith(measure);
