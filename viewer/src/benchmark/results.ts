/** The benchmark's results as numbers in a table, and as text to send to someone (#71). */
import { graphicsMs } from '../quality/report.ts';
import type { DrawingReport } from '../quality/report.ts';
import type { Step } from './plan.ts';

/** What came of a step: a report, or if nothing was drawn, what the viewer said last. */
export type Outcome =
  { readonly report: DrawingReport } | { readonly report?: undefined; readonly reason: string };

export type Result = Outcome & { readonly step: Step };

/** Pictures a second that count as 60: a screen that shows 60 seldom shows quite as many. */
const ENOUGH_PER_S = 59;

/** The table's columns. */
export const COLUMNS = [
  'Quality',
  'View',
  'Frames/s',
  'Slowest ms',
  'Processor ms',
  'Graphics ms',
  '60 fps',
  'Graphics by part, ms',
] as const;

/** Whether 60 pictures a second were drawn. The page never gets far ahead of the graphics card, so all were seen. */
function keepsUp({ framesPerSecond }: DrawingReport): string {
  return framesPerSecond >= ENOUGH_PER_S ? 'yes' : 'no';
}

/** A result as the texts of its row. */
export function cellsOf(result: Result): readonly string[] {
  const { step, report } = result;
  const names = [step.tier, step.view.name];
  if (report === undefined) {
    // The text goes into a row of a table in Markdown.
    const reason = result.reason.replaceAll(/[|\s]+/g, ' ');
    const last = `Nothing was drawn: ${reason === '' ? 'the viewer said nothing' : reason}`;
    return [...names, ...COLUMNS.slice(names.length, -1).map(() => '–'), last];
  }
  return [
    ...names,
    report.framesPerSecond.toFixed(0),
    report.slowestMs.toFixed(0),
    report.processorMs.toFixed(1),
    graphicsMs(report)?.toFixed(1) ?? '–',
    keepsUp(report),
    (report.passes ?? []).map(({ name, gpuMs }) => `${name} ${gpuMs.toFixed(1)}`).join(', '),
  ];
}

/** The results as a table in Markdown under what they were measured on. */
export function textOf(machine: readonly string[], results: readonly Result[]): string {
  const line = (cells: readonly string[]): string => `| ${cells.join(' | ')} |`;
  return [
    ...machine.map((fact) => `- ${fact}`),
    '',
    line(COLUMNS),
    line(COLUMNS.map(() => '---')),
    ...results.map((result) => line(cellsOf(result))),
    '',
  ].join('\n');
}
