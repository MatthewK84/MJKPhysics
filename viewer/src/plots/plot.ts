/** One plot of the telemetry panel: its heading with the values, and its lines (#40). */
import { write } from '../page.ts';
import type { History } from '../time/history.ts';
import { rangeFor, ticks } from './range.ts';
import type { Range } from './range.ts';
import type { Line, Signal } from './signals.ts';
import { GROUPS, GROUP_MS, Trace, WINDOW_MS, firstGroup } from './trace.ts';

/** Room for the numbers left of the lines, and for the lines' width right of them, in CSS pixels. */
export const LEFT = 44;
export const RIGHT = 6;
/** Room above and below the lines for half a number's height. */
const EDGE = 7;
const LINE_WIDTH = 1.5;
const DASHES = [4, 3];
const SECONDS_BETWEEN = 2;

/** What all the plots show at one time. */
export interface View {
  readonly history: History;
  /** The moment at the right end of the lines, or before it while the first seconds are flown. */
  readonly endMs: number;
  /** The moment under the pointer. */
  readonly pointerMs: number | undefined;
}

/** Colors and type for the canvas, from tokens.css. */
export interface PlotStyle {
  readonly font: string;
  readonly text: string;
  readonly grid: string;
  readonly pointer: string;
  readonly lineColor: (line: Line) => string;
}

interface DrawnLine {
  readonly column: number;
  readonly color: string;
  readonly dashed: boolean;
  readonly trace: Trace;
}

/** The heading's value of one line. */
interface Readout {
  readonly column: number;
  readonly value: HTMLElement;
}

/** The moment at the left end of the plots. */
export function startOf(endMs: number): number {
  return Math.max(endMs - WINDOW_MS, 0);
}

/** `value` with `digits` decimals, or a dash if there is none. */
export function reading(value: number, digits: number): string {
  if (Number.isNaN(value)) {
    return '–';
  }
  const text = value.toFixed(digits);
  return Number(text) === 0 ? (0).toFixed(digits) : text;
}

function make(
  tag: string,
  className: string,
  ...children: readonly (Node | string)[]
): HTMLElement {
  const made = document.createElement(tag);
  made.className = className;
  made.append(...children);
  return made;
}

/** What `signal` draws, the setpoints first so that they lie under the lines. */
function linesOf(
  { lines }: Signal,
  fields: readonly string[],
  { lineColor }: PlotStyle,
): readonly DrawnLine[] {
  const drawn = (line: Line, field: string, dashed: boolean): DrawnLine => ({
    column: fields.indexOf(field),
    color: lineColor(line),
    dashed,
    trace: new Trace(),
  });
  return [
    ...lines.flatMap((line) =>
      line.setpoint === undefined ? [] : [drawn(line, line.setpoint, true)],
    ),
    ...lines.map((line) => drawn(line, line.field, false)),
  ];
}

export class Plot {
  /** The plot, to put into the page. */
  readonly element: HTMLElement;
  readonly #canvas = document.createElement('canvas');
  readonly #signal: Signal;
  readonly #style: PlotStyle;
  readonly #lines: readonly DrawnLine[];
  readonly #readouts: readonly Readout[];
  readonly #context: CanvasRenderingContext2D;
  readonly #sizes: ResizeObserver;
  /** In CSS pixels. */
  #width = 0;
  #height = 0;
  /** What was drawn last, to leave an idle plot alone. */
  #drawn: Pick<View, 'endMs' | 'pointerMs'> | undefined;

  constructor(signal: Signal, fields: readonly string[], style: PlotStyle) {
    const context = this.#canvas.getContext('2d');
    if (context === null) {
      throw new Error('This browser cannot draw the telemetry');
    }
    this.#context = context;
    this.#signal = signal;
    this.#style = style;
    this.#lines = linesOf(signal, fields, style);
    this.#readouts = signal.lines.map(({ field }) => ({
      column: fields.indexOf(field),
      value: make('dd', '', '–'),
    }));
    this.#canvas.setAttribute('role', 'img');
    this.#canvas.setAttribute('aria-label', `${signal.title} over the last 10 seconds`);
    const area = make('div', 'plot-area', this.#canvas);
    this.element = make('section', 'plot', this.#heading(), area);
    this.#sizes = new ResizeObserver(([entry]) => {
      this.#resize(entry?.contentRect);
    });
    this.#sizes.observe(area);
  }

  /** Lets go of the page. */
  dispose(): void {
    this.#sizes.disconnect();
    this.element.remove();
  }

  /** Draws `view`, unless it is what is there already. True if it drew. */
  draw(view: View): boolean {
    const { endMs, pointerMs } = view;
    const same = this.#drawn?.endMs === endMs && this.#drawn.pointerMs === pointerMs;
    if (same || this.#width === 0 || this.#height === 0) {
      return false;
    }
    this.#drawn = { endMs, pointerMs };
    this.#write(view);
    this.#context.clearRect(0, 0, this.#width, this.#height);
    const range = this.#read(view);
    if (range === undefined) {
      this.#sayAbsent();
      return true;
    }
    this.#drawGrid(range, startOf(endMs));
    for (const line of this.#lines) {
      this.#drawLine(line, range, endMs);
    }
    if (pointerMs !== undefined) {
      this.#drawPointer(this.#x(pointerMs - startOf(endMs)));
    }
    return true;
  }

  #heading(): HTMLElement {
    const { title, unit, lines } = this.#signal;
    const keys = lines.map(({ name, color }, index) => {
      const key = make('i', 'line-key');
      key.style.setProperty('--line', `var(--line-${color})`);
      const value = this.#readouts[index]?.value ?? '';
      return make('div', '', key, make('dt', lines.length === 1 ? 'hidden-name' : '', name), value);
    });
    const name = make('h3', '', title, ' ', make('span', 'unit', unit));
    return make('header', 'plot-heading', name, make('dl', 'keys', ...keys));
  }

  /** Reads the lines, and returns the range that holds them; nothing if there is no value. */
  #read({ history, endMs }: View): Range | undefined {
    const { wraps, scale } = this.#signal;
    let [low, high] = [Infinity, -Infinity];
    for (const { column, trace } of this.#lines) {
      trace.read({ history, column, wraps }, endMs);
      for (let index = 0; index < GROUPS; index += 1) {
        const [one, other] = [(trace.low[index] ?? 0) * scale, (trace.high[index] ?? 0) * scale];
        // A comparison with NaN is false, so a gap changes neither.
        low = one < low ? one : low;
        low = other < low ? other : low;
        high = one > high ? one : high;
        high = other > high ? other : high;
      }
    }
    return low > high ? undefined : rangeFor(low, high, this.#signal);
  }

  /** Writes the values under the pointer, or else the latest. */
  #write({ history, endMs, pointerMs }: View): void {
    const row = history.before(pointerMs ?? endMs);
    const { scale, digits } = this.#signal;
    for (const { column, value } of this.#readouts) {
      write(value, reading((row?.[column] ?? Number.NaN) * scale, digits));
    }
  }

  #x(sinceStartMs: number): number {
    return LEFT + (sinceStartMs / WINDOW_MS) * (this.#width - LEFT - RIGHT);
  }

  #y(value: number, { low, high }: Range): number {
    return EDGE + ((high - value) / (high - low)) * (this.#height - 2 * EDGE);
  }

  #drawGrid(range: Range, startMs: number): void {
    const [context, style] = [this.#context, this.#style];
    context.strokeStyle = style.grid;
    context.fillStyle = style.text;
    context.lineWidth = 1;
    context.textAlign = 'right';
    context.beginPath();
    for (const { value, text } of ticks(range)) {
      // On half a pixel, a line one pixel wide is sharp.
      const y = Math.round(this.#y(value, range)) + 0.5;
      context.moveTo(LEFT, y);
      context.lineTo(this.#width - RIGHT, y);
      context.fillText(text, LEFT - EDGE, y);
    }
    const between = SECONDS_BETWEEN * 1000;
    for (
      let at = Math.ceil(startMs / between) * between;
      at <= startMs + WINDOW_MS;
      at += between
    ) {
      const x = Math.round(this.#x(at - startMs)) + 0.5;
      context.moveTo(x, EDGE);
      context.lineTo(x, this.#height - EDGE);
    }
    context.stroke();
  }

  #drawLine({ trace, color, dashed }: DrawnLine, range: Range, endMs: number): void {
    const context = this.#context;
    const [scale, first] = [this.#signal.scale, firstGroup(endMs) * GROUP_MS - startOf(endMs)];
    const farthest = this.#signal.wraps ? Math.PI * Math.abs(scale) : Infinity;
    context.strokeStyle = color;
    context.lineWidth = LINE_WIDTH;
    context.setLineDash(dashed ? DASHES : []);
    context.beginPath();
    let last = Number.NaN;
    for (let index = 0; index < GROUPS; index += 1) {
      const [one, other] = [(trace.low[index] ?? 0) * scale, (trace.high[index] ?? 0) * scale];
      const x = this.#x(first + index * GROUP_MS);
      // Goes on with whichever end is nearer, so that a falling line falls evenly.
      const [near, far] =
        Math.abs(other - last) < Math.abs(one - last) ? [other, one] : [one, other];
      if (Math.abs(near - last) < farthest) {
        context.lineTo(x, this.#y(near, range));
      } else {
        context.moveTo(x, this.#y(near, range));
      }
      if (far !== near) {
        context.lineTo(x, this.#y(far, range));
      }
      last = far;
    }
    context.stroke();
    context.setLineDash([]);
  }

  #drawPointer(x: number): void {
    const context = this.#context;
    context.strokeStyle = this.#style.pointer;
    context.lineWidth = 1;
    context.beginPath();
    context.moveTo(Math.round(x) + 0.5, EDGE);
    context.lineTo(Math.round(x) + 0.5, this.#height - EDGE);
    context.stroke();
  }

  #sayAbsent(): void {
    this.#context.fillStyle = this.#style.text;
    this.#context.textAlign = 'left';
    this.#context.fillText(this.#signal.absent, LEFT, this.#height / 2);
  }

  /** Fits the canvas to the page, with a pixel of its own for each of the screen's. */
  #resize(size: DOMRectReadOnly | undefined): void {
    this.#width = Math.floor(size?.width ?? 0);
    this.#height = Math.floor(size?.height ?? 0);
    const ratio = window.devicePixelRatio;
    this.#canvas.width = Math.round(this.#width * ratio);
    this.#canvas.height = Math.round(this.#height * ratio);
    // A new size forgets these too.
    this.#context.scale(ratio, ratio);
    this.#context.font = this.#style.font;
    this.#context.textBaseline = 'middle';
    this.#context.lineJoin = 'round';
    this.#drawn = undefined;
  }
}
