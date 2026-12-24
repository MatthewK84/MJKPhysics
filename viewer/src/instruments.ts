/** The instruments over the scene and the plots beside it, and what they cost (#40). */
import { rotorsOf } from './airframe/shape.ts';
import type { AirframeShape } from './airframe/shape.ts';
import { CostMeter } from './cost.ts';
import { Hud } from './hud/hud.ts';
import { button, element, isFilledIn, write } from './page.ts';
import { PlotPanel } from './plots/panel.ts';
import { rotorNames } from './plots/rotor-names.ts';
import { signalsOf } from './plots/signals.ts';
import type { History } from './time/history.ts';

export class Instruments {
  readonly #hud = new Hud();
  readonly #plots = new PlotPanel();
  readonly #meter = new CostMeter();
  readonly #cost = element('cost');
  readonly #toggle = button('instruments');
  readonly #parts = [element('hud'), element('telemetry')];
  #on = true;

  constructor(on: boolean) {
    this.#show(on);
    this.#toggle.disabled = false;
    this.#toggle.addEventListener('click', () => {
      this.#show(!this.#on);
    });
    addEventListener('keydown', (event) => {
      const { code, ctrlKey, metaKey, altKey, repeat } = event;
      const held = ctrlKey || metaKey || altKey || repeat;
      if (code === 'KeyI' && !held && !isFilledIn(event)) {
        this.#show(!this.#on);
      }
    });
  }

  /** A flight of `shape` begins, whose rows have these fields. */
  begin(shape: AirframeShape, fields: readonly string[]): void {
    this.#hud.setFields(fields);
    this.#plots.plot(signalsOf(rotorNames(rotorsOf(shape))), fields);
  }

  /** Shows the flight at `flightMs`, in the picture at `nowMs`. */
  frame(nowMs: number, history: History, flightMs: number): void {
    const row = history.before(flightMs);
    if (!this.#on || row === undefined) {
      return;
    }
    const started = performance.now();
    this.#hud.show(nowMs, row);
    this.#plots.frame(nowMs, history, flightMs);
    const mean = this.#meter.add(nowMs, performance.now() - started);
    if (mean !== undefined) {
      write(this.#cost, `${mean.toFixed(2)} ms`);
    }
  }

  #show(on: boolean): void {
    this.#on = on;
    this.#toggle.setAttribute('aria-pressed', String(on));
    for (const part of this.#parts) {
      part.hidden = !on;
    }
  }
}
