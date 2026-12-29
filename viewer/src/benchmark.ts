/** The benchmark page: draws every level of quality on this computer, and says what each takes (#71). */
import './styles/fonts.css';
import './styles/tokens.css';
import './styles/shell.css';
import './styles/benchmark.css';

import { SIZE, STEPS, addressOfStep } from './benchmark/plan.ts';
import { cellsOf, textOf } from './benchmark/results.ts';
import type { Result } from './benchmark/results.ts';
import { watchStep } from './benchmark/watch.ts';
import { button, element, write } from './page.ts';

/** The graphics card's name, as far as the browser tells it. */
function cardName(): string {
  const graphics = document.createElement('canvas').getContext('webgl2');
  const names = graphics?.getExtension('WEBGL_debug_renderer_info');
  const name: unknown =
    graphics === null || names === null || names === undefined
      ? undefined
      : graphics.getParameter(names.UNMASKED_RENDERER_WEBGL);
  return typeof name === 'string' ? name : 'not known';
}

/** What the results were measured on. */
function machine(results: readonly Result[]): readonly string[] {
  const graphics = results.find(({ report }) => report !== undefined)?.report?.graphics;
  return [
    `Graphics card: ${cardName()}`,
    `Graphics: ${graphics ?? 'none'}`,
    `Browser: ${navigator.userAgent}`,
    `Picture: ${SIZE}`,
  ];
}

function preview(): HTMLIFrameElement {
  const frame = element('preview');
  if (!(frame instanceof HTMLIFrameElement)) {
    throw new Error('#preview in benchmark.html is not a frame');
  }
  return frame;
}

/** Runs the steps one after another, since two at once would slow each other down. */
async function run(rows: HTMLTableSectionElement): Promise<readonly Result[]> {
  const progress = element('progress');
  const frame = preview();
  const graphics = new URLSearchParams(location.search).get('graphics');
  const results: Result[] = [];
  for (const [index, step] of STEPS.entries()) {
    write(progress, `Step ${String(index + 1)} of ${String(STEPS.length)}: ${step.tier}`);
    const result: Result = { step, ...(await watchStep(frame, addressOfStep(step, graphics))) };
    results.push(result);
    const row = rows.insertRow();
    for (const text of cellsOf(result)) {
      row.insertCell().append(text);
    }
  }
  frame.removeAttribute('src');
  write(progress, `Done: ${String(results.length)} steps`);
  return results;
}

function start(): void {
  const begin = button('begin');
  const copy = button('copy');
  const [rows] = document.getElementsByTagName('tbody');
  if (rows === undefined) {
    throw new Error('benchmark.html has no table');
  }
  const text = element('text');
  const fail = (error: unknown): void => {
    write(element('progress'), `Failed: ${error instanceof Error ? error.message : String(error)}`);
    begin.disabled = false;
  };
  begin.addEventListener('click', () => {
    begin.disabled = true;
    copy.hidden = true;
    rows.replaceChildren();
    run(rows)
      .then((results) => {
        write(text, textOf(machine(results), results));
        begin.disabled = false;
        copy.hidden = false;
      })
      .catch(fail);
  });
  copy.addEventListener('click', () => {
    navigator.clipboard
      .writeText(text.textContent)
      .then(() => {
        write(element('progress'), 'Copied');
      })
      .catch(fail);
  });
}

start();
