/** Frames drawn over the last second: how many, and the longest wait for one. */

/** What the last second of drawing looked like. */
export interface FrameRate {
  readonly framesPerSecond: number;
  readonly slowestMs: number;
}

const WINDOW_MS = 1000;

/** Counts frames a second at a time. */
export class FrameRateMeter {
  #windowStartMs: number | undefined;
  #previousMs = 0;
  #frames = 0;
  #slowestMs = 0;

  /** Records a frame drawn at `nowMs`; returns the last second's rate each time one ends. */
  frame(nowMs: number): FrameRate | undefined {
    if (this.#windowStartMs === undefined) {
      this.#restart(nowMs);
      return undefined;
    }
    this.#frames += 1;
    this.#slowestMs = Math.max(this.#slowestMs, nowMs - this.#previousMs);
    this.#previousMs = nowMs;
    const elapsedMs = nowMs - this.#windowStartMs;
    if (elapsedMs < WINDOW_MS) {
      return undefined;
    }
    const rate = {
      framesPerSecond: (this.#frames * 1000) / elapsedMs,
      slowestMs: this.#slowestMs,
    };
    this.#restart(nowMs);
    return rate;
  }

  #restart(nowMs: number): void {
    this.#windowStartMs = nowMs;
    this.#previousMs = nowMs;
    this.#frames = 0;
    this.#slowestMs = 0;
  }
}
