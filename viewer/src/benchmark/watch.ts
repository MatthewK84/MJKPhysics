/** Draws one step in a frame of the page, and waits for what it says (#71). */
import { isDrawingReport, meanOf } from '../quality/report.ts';
import type { DrawingReport } from '../quality/report.ts';
import { Patience } from './patience.ts';
import type { Outcome } from './results.ts';

/** Reports that are left out first: shaders are still being made. */
const WARM_UP = 3;
const MEASURED = 4;

/** What the viewer in `frame` says about itself, for a step that drew nothing. */
function saidBy(frame: HTMLIFrameElement): string {
  const texts = ['status', 'reason'].map(
    (id) => frame.contentDocument?.getElementById(id)?.textContent.trim() ?? '',
  );
  return texts.filter((text) => text !== '').join(', ');
}

/** Opens `address` in `frame`, and gives the mean of its reports, or why there are none. */
export async function watchStep(frame: HTMLIFrameElement, address: string): Promise<Outcome> {
  const reports: DrawingReport[] = [];
  const patience = new Patience();
  const listen = ({ data, source }: MessageEvent<unknown>): void => {
    if (source === frame.contentWindow && isDrawingReport(data)) {
      reports.push(data);
      patience.heard();
    }
  };
  // Pictures from before and after a pause are not one measurement: the step starts over.
  const forget = (): void => {
    if (document.hidden) {
      reports.length = 0;
    }
  };
  addEventListener('message', listen);
  document.addEventListener('visibilitychange', forget);
  frame.setAttribute('src', address);
  while (reports.length < WARM_UP + MEASURED && !patience.isOver) {
    patience.repaint(await new Promise<number>(requestAnimationFrame));
  }
  removeEventListener('message', listen);
  document.removeEventListener('visibilitychange', forget);
  const report = meanOf(reports.slice(WARM_UP));
  return report === undefined ? { reason: saidBy(frame) } : { report };
}
