/** The benchmark's results as numbers in a table, and as text to send to someone (#71). */
import { graphicsMs } from '../quality/report.ts';
import type { DrawingReport } from '../quality/report.ts';
import type { Step } from './plan.ts';

/** What came of a step: none if nothing was drawn. */
export interface Result {
  readonly step: Step;
  readonly report: DrawingReport | undefined;
}

/** What a picture may take at 60 a second. */
const LIMIT_MS = 1000 / 60;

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

/** Whether the processor and the graphics card, which work side by side, both keep up. */
function keepsUp(report: DrawingReport): string {
  const card = graphicsMs(report);
  if (card === undefined) {
    return 'not known';
  }
  return Math.max(card, report.processorMs) <= LIMIT_MS ? 'yes' : 'no';
}

/** A result as the texts of its row. */
export function cellsOf({ step, report }: Result): readonly string[] {
  const names = [step.tier, step.view.name];
  if (report === undefined) {
    return [...names, ...COLUMNS.slice(names.length, -1).map(() => '–'), 'Nothing was drawn'];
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
