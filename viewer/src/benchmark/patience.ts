/** How long the benchmark waits for a step to say something (#71). */

/** After this long without a report, nothing will come. */
const PATIENCE_MS = 30_000;
/** A longer wait between two repaints is a page that the browser paused, or a computer that is busy. */
const LONGEST_MS = 1000;

/**
 * Runs out only while the page is repainted. Browsers pause a page behind other windows or tabs, and when the
 * screen sleeps. What is drawn in it waits then, and so must this.
 */
export class Patience {
  #quietMs = 0;
  #lastMs: number | undefined;

  /** The page is repainted at `timeMs`. */
  repaint(timeMs: number): void {
    this.#quietMs += Math.min(timeMs - (this.#lastMs ?? timeMs), LONGEST_MS);
    this.#lastMs = timeMs;
  }

  /** Something came. */
  heard(): void {
    this.#quietMs = 0;
  }

  get isOver(): boolean {
    return this.#quietMs >= PATIENCE_MS;
  }
}
