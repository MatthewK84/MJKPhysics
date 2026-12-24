/** The time that a part of the page takes of each picture, on average. */

/** Browsers count time in steps of up to 0.1 ms, so only many pictures together say how long one takes. */
const WINDOW_MS = 1000;
const LEAST_PICTURES = 10;

export class CostMeter {
  #startMs: number | undefined;
  #totalMs = 0;
  #pictures = 0;

  /** Adds a picture at `nowMs` that took `costMs`; returns the mean about once a second. */
  add(nowMs: number, costMs: number): number | undefined {
    this.#startMs ??= nowMs;
    this.#totalMs += costMs;
    this.#pictures += 1;
    if (nowMs - this.#startMs < WINDOW_MS || this.#pictures < LEAST_PICTURES) {
      return undefined;
    }
    const mean = this.#totalMs / this.#pictures;
    this.#startMs = nowMs;
    this.#totalMs = 0;
    this.#pictures = 0;
    return mean;
  }
}
