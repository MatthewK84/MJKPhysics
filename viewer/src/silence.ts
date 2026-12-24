/** How long a running flight has sent nothing, so that the page never passes an old picture off as now. */

/** Silence for this long is worth telling. The worker reports every few milliseconds. */
const PATIENCE_MS = 1000;

/**
 * The most that one frame adds to the silence. After a long one, news can be waiting behind it that
 * the page has not had time to read, for example when the page was hidden.
 */
const MOST_A_FRAME_MS = 250;

/** Notices when a flight that should go on is not heard from. Times are on the page's clock. */
export class SilenceMeter {
  /** When the flight was last heard; none if there is nothing to wait for. */
  #heardMs: number | undefined;
  #previousMs = 0;
  #silentMs = 0;

  /** Records news at `nowMs`, and whether `more` should follow by itself. */
  heard(nowMs: number, more: boolean): void {
    this.#heardMs = more ? nowMs : undefined;
    this.#previousMs = nowMs;
    this.#silentMs = 0;
  }

  /** The age of the last news in milliseconds at a frame drawn at `nowMs`, if it is overdue. */
  frame(nowMs: number): number | undefined {
    if (this.#heardMs === undefined) {
      return undefined;
    }
    // A frame is timed from its start, which can be before news that came just ahead of it.
    const waitedMs = Math.max(nowMs - this.#previousMs, 0);
    this.#silentMs += Math.min(waitedMs, MOST_A_FRAME_MS);
    this.#previousMs = Math.max(nowMs, this.#previousMs);
    return this.#silentMs < PATIENCE_MS ? undefined : nowMs - this.#heardMs;
  }
}
