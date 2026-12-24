/**
 * The telemetry beside the scene: six plots of the last ten seconds (#40).
 *
 * At most one plot is drawn in each picture, and each at most ten times a second, so that the panel
 * takes the same small part of every picture instead of a large part of some.
 */
import { element, write } from '../page.ts';
import type { History } from '../time/history.ts';
import { LEFT, Plot, RIGHT, startOf } from './plot.ts';
import type { PlotStyle } from './plot.ts';
import type { Signal } from './signals.ts';
import { WINDOW_MS } from './trace.ts';

/** Between two drawings of one plot. */
const REDRAW_MS = 100;

/** The value of the design token called `--<name>`. */
function token(name: string): string {
  return getComputedStyle(document.documentElement).getPropertyValue(`--${name}`).trim();
}

function plotStyle(): PlotStyle {
  return {
    font: `${token('text-xs')} ${token('font-mono')}`,
    text: token('text-muted'),
    grid: token('border'),
    pointer: token('text-secondary'),
    lineColor: ({ color }) => token(`line-${color}`),
  };
}

export class PlotPanel {
  readonly #place = element('plots');
  readonly #span = element('span');
  #plots: readonly { readonly plot: Plot; drawnMs: number }[] = [];
  /** The plot whose turn it is. */
  #turn = 0;
  /** Where the pointer is, from 0 at the lines' left end to 1. */
  #pointer: number | undefined;

  constructor() {
    this.#place.addEventListener('pointermove', ({ target, offsetX }) => {
      if (target instanceof HTMLCanvasElement) {
        const part = (offsetX - LEFT) / (target.clientWidth - LEFT - RIGHT);
        this.#pointer = Math.min(Math.max(part, 0), 1);
      }
    });
    this.#place.addEventListener('pointerleave', () => {
      this.#pointer = undefined;
    });
  }

  /** Plots `signals` from now on, of rows whose numbers are called `fields`. */
  plot(signals: readonly Signal[], fields: readonly string[]): void {
    for (const { plot } of this.#plots) {
      plot.dispose();
    }
    const style = plotStyle();
    this.#plots = signals.map((signal) => ({
      plot: new Plot(signal, fields, style),
      drawnMs: -Infinity,
    }));
    this.#place.append(...this.#plots.map(({ plot }) => plot.element));
  }

  /** Draws the plot whose turn it is, for a picture at `nowMs` that shows the flight at `endMs`. */
  frame(nowMs: number, history: History, endMs: number): void {
    const turn = this.#plots[this.#turn];
    if (turn === undefined || nowMs - turn.drawnMs < REDRAW_MS) {
      return;
    }
    const pointerMs = this.#pointerMs(endMs);
    turn.drawnMs = nowMs;
    turn.plot.draw({ history, endMs, pointerMs });
    this.#turn = (this.#turn + 1) % this.#plots.length;
    const shown =
      pointerMs === undefined ? '10 s, grid 2 s' : `at ${(pointerMs / 1000).toFixed(2)} s`;
    write(this.#span, shown);
  }

  /** The moment under the pointer, if it has been flown. */
  #pointerMs(endMs: number): number | undefined {
    return this.#pointer === undefined
      ? undefined
      : Math.min(startOf(endMs) + this.#pointer * WINDOW_MS, endMs);
  }
}
