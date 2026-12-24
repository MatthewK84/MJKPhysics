/** The instruments over the scene: attitude, height, speeds and battery (#40). */
import { element, write } from '../page.ts';
import { reading } from '../plots/plot.ts';
import { Horizon } from './horizon.ts';

/** Numbers that change faster than this can't be read. */
const REWRITE_MS = 100;

/** What is written where: a field of the engine's, and how. */
interface Dial {
  readonly place: HTMLElement;
  readonly field: string;
  readonly scale: number;
  readonly digits: number;
  /** A field without which this one means nothing. */
  readonly needs: string;
}

function dial(id: string, field: string, digits: number, scale = 1, needs = field): Dial {
  return { place: element(id), field, scale, digits, needs };
}

export class Hud {
  readonly #horizon = new Horizon(element('horizon'));
  readonly #dials: readonly Dial[] = [
    dial('height', 'down', 2, -1),
    dial('airspeed', 'airspeed', 1),
    dial('ground-speed', 'ground_speed', 1),
    dial('voltage', 'bus_voltage', 2),
    // The state has 0 A for a vehicle whose motor model has no current.
    dial('current', 'battery_current', 1, 1, 'rotor_current_0'),
  ];
  #columns: ReadonlyMap<string, number> = new Map();
  #writtenMs = -Infinity;

  /** The names of a row's numbers, in order. */
  setFields(fields: readonly string[]): void {
    this.#columns = new Map(fields.map((name, index) => [name, index]));
  }

  /** Shows `row` in a picture at `nowMs`. */
  show(nowMs: number, row: Float64Array): void {
    this.#horizon.show(this.#value(row, 'roll'), this.#value(row, 'pitch'));
    if (nowMs - this.#writtenMs >= REWRITE_MS) {
      this.#writtenMs = nowMs;
      for (const { place, field, scale, digits, needs } of this.#dials) {
        const known = !Number.isNaN(this.#value(row, needs));
        write(place, reading(known ? this.#value(row, field) * scale : Number.NaN, digits));
      }
    }
  }

  #value(row: Float64Array, field: string): number {
    return row[this.#columns.get(field) ?? -1] ?? Number.NaN;
  }
}
