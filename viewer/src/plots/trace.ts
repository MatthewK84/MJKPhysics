/**
 * One quantity over the last seconds, reduced to what a plot can show (#40).
 *
 * A plot is a few hundred pixels wide and has 1250 rows to show. The rows are put together four at a
 * time, and of each four the least and the greatest value are kept, so a spike of one row is still
 * seen. The groups are the same from one picture to the next, so a line does not shimmer as it moves.
 */
import { ROW_TICKS } from '../physics/pacer.ts';
import type { History } from '../time/history.ts';

/** How much of the flight a plot shows. */
export const WINDOW_MS = 10_000;
/** Rows that are put together. */
const GROUP = 4;
/** The time that a group covers. */
export const GROUP_MS = GROUP * ROW_TICKS;
/** Groups in a window, a part of one at each end included. */
export const GROUPS = Math.ceil(WINDOW_MS / GROUP_MS) + 1;

/** What a trace reads. */
export interface Source {
  readonly history: History;
  /** The place of the quantity in a row. */
  readonly column: number;
  /** An angle in radians that goes on at -π after π. */
  readonly wraps: boolean;
}

/** The first group of the window that ends at `endMs`. */
export function firstGroup(endMs: number): number {
  return Math.ceil(Math.max(endMs - WINDOW_MS, 0) / GROUP_MS);
}

export class Trace {
  /** The least and the greatest value of each group; NaN where there is none. */
  readonly low = new Float64Array(GROUPS);
  readonly high = new Float64Array(GROUPS);

  /** Reads the window of `source` that ends at `endMs`. What was flown after it is left out. */
  read(source: Source, endMs: number): void {
    const first = firstGroup(endMs);
    const lastSlot = source.history.slotOf(endMs);
    for (let index = 0; index < GROUPS; index += 1) {
      this.#join(source, index, (first + index) * GROUP, lastSlot);
    }
  }

  /** Finds the least and the greatest of a group whose first slot is `start`. */
  #join({ history, column, wraps }: Source, index: number, start: number, lastSlot: number): void {
    let [low, high] = [Infinity, -Infinity];
    for (let slot = start; slot < start + GROUP && slot <= lastSlot; slot += 1) {
      const value = history.value(slot, column);
      // A comparison with NaN is false, so a gap changes neither.
      low = value < low ? value : low;
      high = value > high ? value : high;
    }
    // Nothing turns by half a turn in 32 ms, so such an angle has gone from one end of its scale to the other.
    const known = low <= high && !(wraps && high - low > Math.PI);
    this.low[index] = known ? low : Number.NaN;
    this.high[index] = known ? high : Number.NaN;
  }
}
