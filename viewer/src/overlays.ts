/** The debug overlays: their button and list on the page, and what they draw in the scene (#41). */
import { Group } from 'three/webgpu';

import { rotorsOf } from './airframe/shape.ts';
import type { AirframeShape } from './airframe/shape.ts';
import { CostMeter } from './cost.ts';
import { Figure } from './overlays/figure.ts';
import type { Moment } from './overlays/figure.ts';
import { Menu } from './overlays/menu.ts';
import type { OverlayName } from './overlays/names.ts';
import { paletteFor } from './overlays/palette.ts';
import { button, element, isFilledIn, write } from './page.ts';

/** A flight to draw over. */
interface Flight {
  readonly shape: AirframeShape;
  readonly fields: readonly string[];
  readonly slots: number;
}

export class Overlays {
  /** To put into the scene. */
  readonly group = new Group();
  #exposure: number;
  readonly #on: Set<OverlayName>;
  readonly #menu: Menu;
  readonly #list = element('overlay-list');
  readonly #toggle = button('overlays');
  readonly #meter = new CostMeter();
  readonly #cost = element('overlay-cost');
  #figure: Figure | undefined;
  /** What the flight's drawing is made of, to make it again in other light. */
  #flight: Flight | undefined;
  #isOpen = false;
  #changes = 0;

  /** For a camera with this `exposure`, with the overlays in `on` to begin with. */
  constructor(exposure: number, on: readonly OverlayName[]) {
    this.#exposure = exposure;
    this.#on = new Set(on);
    this.#menu = new Menu((name) => {
      this.#change(name);
    });
    this.#menu.mark(this.#on);
    this.#toggle.disabled = false;
    this.#toggle.addEventListener('click', () => {
      this.#open(!this.#isOpen);
    });
    addEventListener('keydown', (event) => {
      const { code, ctrlKey, metaKey, altKey, repeat } = event;
      const held = ctrlKey || metaKey || altKey || repeat;
      if (code === 'KeyO' && !held && !isFilledIn(event)) {
        this.#open(!this.#isOpen);
      }
    });
  }

  /** A flight of `shape` begins, whose rows have these `fields`, and `slots` of them at most. */
  begin(shape: AirframeShape, fields: readonly string[], slots: number): void {
    this.#flight = { shape, fields, slots };
    this.#draw(this.#flight);
    this.#menu.begin(shape, fields);
  }

  /** Has the drawings look the same to a camera that now has this `exposure`. */
  expose(exposure: number): void {
    this.#exposure = exposure;
    if (this.#flight !== undefined) {
      this.#draw(this.#flight);
    }
  }

  #draw({ shape, fields, slots }: Flight): void {
    this.#figure?.dispose();
    const palette = paletteFor(this.#exposure, rotorsOf(shape).length);
    this.#figure = new Figure(shape, fields, slots, palette);
    this.group.add(this.#figure.group);
  }

  /** Shows the flight at `moment`, in the picture at `nowMs`. */
  frame(nowMs: number, moment: Moment): void {
    const started = performance.now();
    this.#figure?.show(this.#on, moment);
    if (this.#isOpen) {
      this.#menu.show(nowMs, moment.row);
    }
    const mean = this.#meter.add(nowMs, performance.now() - started);
    if (mean !== undefined) {
      write(this.#cost, `${mean.toFixed(2)} ms`);
    }
  }

  #change(name: OverlayName): void {
    if (!this.#on.delete(name)) {
      this.#on.add(name);
    }
    this.#menu.mark(this.#on);
    this.#changes += 1;
  }

  /** How often other overlays were chosen, which changes what is drawn at the same moment. */
  get changes(): number {
    return this.#changes;
  }

  #open(open: boolean): void {
    this.#isOpen = open;
    this.#list.hidden = !open;
    this.#toggle.setAttribute('aria-expanded', String(open));
  }
}
