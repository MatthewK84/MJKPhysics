/** Draws one step in a frame of the page, and waits for what it says (#71). */
import { isDrawingReport, meanOf } from '../quality/report.ts';
import type { DrawingReport } from '../quality/report.ts';
import { Patience } from './patience.ts';
import type { Outcome } from './results.ts';

/** Reports that are left out first: shaders are still being made. */
const WARM_UP = 3;
const MEASURED = 4;

/** Where the viewer's page says how it is, what draws, and why it failed. */
const SAID = ['status', 'graphics', 'reason'] as const;

/** What the viewer in `frame` says about itself, for a step that drew nothing, and its first error. */
function saidBy(frame: HTMLIFrameElement, [error = '']: readonly string[]): string {
  const texts = SAID.map(
    (id) => frame.contentDocument?.getElementById(id)?.textContent.trim() ?? '',
  );
  return [...texts, error].filter((text) => text !== '').join(', ');
}

/** Opens `address` in `frame`, and gives the mean of its reports, or why there are none. */
export async function watchStep(frame: HTMLIFrameElement, address: string): Promise<Outcome> {
  const reports: DrawingReport[] = [];
  const errors: string[] = [];
  const patience = new Patience();
  // The frame has another window for each page that it opens.
  const overhear = (): void => {
    frame.contentWindow?.addEventListener('error', ({ message }) => {
      errors.push(message);
    });
  };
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
  frame.addEventListener('load', overhear);
  addEventListener('message', listen);
  document.addEventListener('visibilitychange', forget);
  frame.setAttribute('src', address);
  while (reports.length < WARM_UP + MEASURED && !patience.isOver) {
    patience.repaint(await new Promise<number>(requestAnimationFrame));
  }
  frame.removeEventListener('load', overhear);
  removeEventListener('message', listen);
  document.removeEventListener('visibilitychange', forget);
  const report = meanOf(reports.slice(WARM_UP));
  return report === undefined ? { reason: saidBy(frame, errors) } : { report };
}
