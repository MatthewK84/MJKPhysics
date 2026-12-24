/**
 * Everything the page has seen of a flight, to look back at any moment of it at once (#40).
 *
 * A row holds a flight's state and telemetry at one moment. There is room for one row in every 8 ms of
 * the scenario, set aside at the start, so a flight never waits for memory. A later row in the same
 * 8 ms replaces the one before.
 */
import { ROW_TICKS } from '../physics/pacer.ts';

export class History {
  /** The numbers in a row. */
  readonly width: number;
  readonly #time: number;
  readonly #rows: Float64Array;
  /** Each slot's time in milliseconds; NaN while it is empty. */
  readonly #times: Float64Array;

  /** For a flight of `lengthMs`, whose rows have `width` numbers and their time in seconds at `time`. */
  constructor(lengthMs: number, width: number, time: number) {
    const slots = Math.floor(lengthMs / ROW_TICKS) + 1;
    this.width = width;
    this.#time = time;
    this.#rows = new Float64Array(slots * width);
    this.#times = new Float64Array(slots).fill(Number.NaN);
  }

  /** The number of slots. */
  get slots(): number {
    return this.#times.length;
  }

  /** Keeps `rows`, one after another. */
  add(rows: Float64Array): void {
    for (let start = 0; start < rows.length; start += this.width) {
      const row = rows.subarray(start, start + this.width);
      const timeMs = Math.round((row[this.#time] ?? Number.NaN) * 1000);
      const slot = this.slotOf(timeMs);
      this.#rows.set(row, slot * this.width);
      this.#times[slot] = timeMs;
    }
  }

  /** Forgets everything after `timeMs`: another flight goes on from there. */
  cut(timeMs: number): void {
    const slot = this.slotOf(timeMs);
    const keep = (this.#times[slot] ?? Number.NaN) <= timeMs ? slot + 1 : slot;
    this.#times.fill(Number.NaN, keep);
  }

  /** The slot that `timeMs` belongs to. */
  slotOf(timeMs: number): number {
    return Math.min(Math.max(Math.floor(timeMs / ROW_TICKS), 0), this.slots - 1);
  }

  /** The row in `slot`, if there is one. It is not a copy. */
  row(slot: number): Float64Array | undefined {
    return Number.isNaN(this.#times[slot] ?? Number.NaN)
      ? undefined
      : this.#rows.subarray(slot * this.width, (slot + 1) * this.width);
  }

  /** The number at `column` of the row in `slot`; NaN if there is no such row. */
  value(slot: number, column: number): number {
    const kept = !Number.isNaN(this.#times[slot] ?? Number.NaN);
    return kept ? (this.#rows[slot * this.width + column] ?? Number.NaN) : Number.NaN;
  }

  /** The last row at or before `timeMs`, or else the first after it. */
  before(timeMs: number): Float64Array | undefined {
    for (let slot = this.slotOf(timeMs); slot >= 0; slot -= 1) {
      if ((this.#times[slot] ?? Number.NaN) <= timeMs) {
        return this.row(slot);
      }
    }
    return this.after(timeMs);
  }

  /** The first row at or after `timeMs`. */
  after(timeMs: number): Float64Array | undefined {
    for (let slot = this.slotOf(timeMs); slot < this.slots; slot += 1) {
      if ((this.#times[slot] ?? Number.NaN) >= timeMs) {
        return this.row(slot);
      }
    }
    return undefined;
  }
}
