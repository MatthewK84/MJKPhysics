/** What drawing takes, second by second, as the viewer tells it to the page and to benchmark.html (#71). */
import type { PassTime } from './pass-times.ts';

/** The last second of drawing. */
export interface DrawingReport {
  readonly kind: 'drawing';
  readonly graphics: string;
  readonly width: number;
  readonly height: number;
  readonly framesPerSecond: number;
  /** The longest wait between two pictures. */
  readonly slowestMs: number;
  /** The page's own work for a picture, on average, on the processor. */
  readonly processorMs: number;
  /** Each part's time on the graphics card. None if the browser can't tell. */
  readonly passes: readonly PassTime[] | undefined;
}

/** Whether `message`, from another page of this site, is a report. */
export function isDrawingReport(message: unknown): message is DrawingReport {
  return (
    typeof message === 'object' &&
    message !== null &&
    'kind' in message &&
    message.kind === 'drawing'
  );
}

/** What a picture takes of the graphics card, all parts together; none if it isn't known. */
export function graphicsMs({ passes }: Pick<DrawingReport, 'passes'>): number | undefined {
  return passes === undefined || passes.length === 0
    ? undefined
    : passes.reduce((sum, { gpuMs }) => sum + gpuMs, 0);
}

/** The mean of several reports about the same picture, and the slowest frame of them all. */
export function meanOf(reports: readonly DrawingReport[]): DrawingReport | undefined {
  const [first] = reports;
  if (first === undefined) {
    return undefined;
  }
  const mean = (value: (report: DrawingReport) => number): number =>
    reports.reduce((sum, report) => sum + value(report), 0) / reports.length;
  const timed = reports.filter(({ passes }) => passes !== undefined && passes.length > 0);
  const names = new Set(timed.flatMap(({ passes }) => passes ?? []).map(({ name }) => name));
  const passes = Array.from(names, (name) => {
    const times = timed.map((report) => report.passes?.find((pass) => pass.name === name));
    const total = times.reduce((sum, pass) => sum + (pass?.gpuMs ?? 0), 0);
    return { name, gpuMs: total / timed.length };
  });
  return {
    ...first,
    framesPerSecond: mean(({ framesPerSecond }) => framesPerSecond),
    slowestMs: Math.max(...reports.map(({ slowestMs }) => slowestMs)),
    processorMs: mean(({ processorMs }) => processorMs),
    passes: timed.length === 0 ? undefined : passes,
  };
}
