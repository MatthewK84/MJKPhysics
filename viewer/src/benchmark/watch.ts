/** Draws one step in a frame of the page, and waits for what it says (#71). */
import { isDrawingReport, meanOf } from '../quality/report.ts';
import type { DrawingReport } from '../quality/report.ts';

/** Reports that are left out first: shaders are still being made. */
const WARM_UP = 3;
const MEASURED = 4;
/** After this long without a report, nothing will come. */
const PATIENCE_MS = 30_000;

/** Opens `address` in `frame`, and gives the mean of its reports; none if it stays silent. */
export async function watchStep(
  frame: HTMLIFrameElement,
  address: string,
): Promise<DrawingReport | undefined> {
  const reports: DrawingReport[] = [];
  const heard = new Promise<void>((resolve) => {
    let waiting = window.setTimeout(resolve, PATIENCE_MS);
    const listen = ({ data, source }: MessageEvent<unknown>): void => {
      if (source !== frame.contentWindow || !isDrawingReport(data)) {
        return;
      }
      reports.push(data);
      window.clearTimeout(waiting);
      if (reports.length < WARM_UP + MEASURED) {
        waiting = window.setTimeout(resolve, PATIENCE_MS);
        return;
      }
      removeEventListener('message', listen);
      resolve();
    };
    addEventListener('message', listen);
  });
  frame.setAttribute('src', address);
  await heard;
  return meanOf(reports.slice(WARM_UP));
}
