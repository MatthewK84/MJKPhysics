/** The list of what each part of a picture takes, which `?timing=on` shows over the scene (#71). */
import type { FrameRate } from '../frame-rate.ts';
import { element } from '../page.ts';
import type { FlightScene } from '../scene.ts';
import type { PassTime } from './pass-times.ts';
import { graphicsMs } from './report.ts';
import type { DrawingReport } from './report.ts';

type Drawn = Pick<FlightScene, 'graphics' | 'load' | 'pictureSize' | 'takePassTimes'>;

function row(name: string, value: string, isTotal: boolean): HTMLTableRowElement {
  const line = document.createElement('tr');
  line.classList.toggle('total', isTotal);
  const heading = document.createElement('th');
  heading.scope = 'row';
  heading.append(name);
  line.append(heading);
  line.insertCell().append(value);
  return line;
}

function partRow({ name, gpuMs }: PassTime): HTMLTableRowElement {
  return row(name, gpuMs.toFixed(2), false);
}

export class DrawingTimes {
  readonly #scene: Drawn;
  readonly #rows = element('timing-rows');
  readonly #size = element('timing-size');
  readonly #load = element('timing-load');
  /** The last that came: a slow graphics card may not have any for each report. */
  #passes: readonly PassTime[] = [];
  #processorMs = 0;
  #pictures = 0;

  /** Shows the list, for what `scene` draws. */
  constructor(scene: Drawn) {
    this.#scene = scene;
    element('timing').hidden = false;
  }

  /** A picture took `processorMs` of the page's time; `rate` is there once a second. */
  frame(processorMs: number, rate: FrameRate | undefined): void {
    this.#processorMs += processorMs;
    this.#pictures += 1;
    if (rate === undefined) {
      return;
    }
    const report: DrawingReport = {
      kind: 'drawing',
      graphics: this.#scene.graphics,
      ...this.#scene.pictureSize,
      ...rate,
      processorMs: this.#processorMs / this.#pictures,
      passes: this.#scene.takePassTimes(),
    };
    this.#processorMs = 0;
    this.#pictures = 0;
    this.#show(report);
    // benchmark.html has this page inside it, and collects what it says.
    if (window.parent !== window) {
      window.parent.postMessage(report, location.origin);
    }
  }

  #show(report: DrawingReport): void {
    const { width, height, processorMs, passes = [] } = report;
    this.#passes = passes.length === 0 ? this.#passes : passes;
    const card = graphicsMs({ passes: this.#passes });
    const { drawCalls, triangles } = this.#scene.load;
    this.#load.replaceChildren(
      `${String(drawCalls)} drawings, ${(triangles / 1e6).toFixed(2)} million triangles`,
    );
    this.#size.replaceChildren(`${String(width)} × ${String(height)}`);
    this.#rows.replaceChildren(
      ...this.#passes.map(partRow),
      row('Graphics card', card === undefined ? 'not known' : card.toFixed(2), true),
      row('Processor', processorMs.toFixed(2), true),
    );
  }
}
