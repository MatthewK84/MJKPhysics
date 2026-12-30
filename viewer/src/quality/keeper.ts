/** Keeps a flight smooth on the screen by drawing fewer points when the graphics card can't keep up (#71). */
import type { Pacer } from './pacer.ts';

/** What draws the pictures. */
export interface Drawn {
  /** Draws this share of the points across and down from now on. */
  readonly thin: (share: number) => void;
}

/** So long after a flight began, it may begin again with another quality without being missed, in milliseconds. */
const EARLY_MS = 30_000;
/** Nor is it missed if nobody saw more pictures of it: finding out takes a very slow card longer than that. */
const EARLY_PICTURES = 30;

/** When the graphics card turned out to be too slow: `early` if the flight may still begin again unnoticed. */
export type TooMuch = 'early' | 'late';

export class Keeper {
  readonly #drawn: Drawn;
  readonly #pacer: Pacer;
  #hasBegun = false;
  #hasTold = false;
  #lastMs: number | undefined;
  #lastFlightMs: number | undefined;
  /** When the flight was first seen to move. How long the page took to get there says nothing about the flight. */
  #movedMs: number | undefined;
  /** Pictures of the flight since then. */
  #pictures = 0;

  constructor(drawn: Drawn, pacer: Pacer) {
    this.#drawn = drawn;
    this.#pacer = pacer;
  }

  /** Everything has come that is drawn: from now on, a slow picture says something. */
  begin(): void {
    this.#hasBegun = true;
  }

  /**
   * The picture after this shows the moment `flightMs`, and is drawn at `timeMs`. Tells once if the graphics card
   * can't keep up with fewer points either.
   */
  frame(timeMs: number, flightMs: number): TooMuch | undefined {
    if (!this.#moves(timeMs, flightMs) || !this.#hasBegun) {
      // What stands still can take its time, and is looked at more closely.
      this.#lastMs = undefined;
      this.#pacer.pause();
      this.#drawn.thin(1);
      return undefined;
    }
    if (this.#lastMs !== undefined) {
      this.#pacer.took(timeMs - this.#lastMs);
    }
    this.#lastMs = timeMs;
    this.#drawn.thin(this.#pacer.share);
    if (!this.#pacer.isHopeless || this.#hasTold) {
      return undefined;
    }
    this.#hasTold = true;
    const isYoung = timeMs - (this.#movedMs ?? timeMs) < EARLY_MS;
    return isYoung || this.#pictures < EARLY_PICTURES ? 'early' : 'late';
  }

  /** Whether the flight moves, and since when. */
  #moves(timeMs: number, flightMs: number): boolean {
    const isMoving = this.#lastFlightMs !== undefined && flightMs !== this.#lastFlightMs;
    this.#lastFlightMs = flightMs;
    if (isMoving) {
      this.#movedMs ??= timeMs;
      this.#pictures += 1;
    }
    return isMoving;
  }
}

/** How many of the page's repaints are looked at to find how long each is shown. */
const REPAINTS = 16;

/** A page in the background is not repainted, and must not wait for it. */
const LONGEST_MS = 1500;

/** The times between the page's next repaints, in milliseconds: as many as there are after a moment. */
export async function repaintIntervals(): Promise<readonly number[]> {
  const timesMs: number[] = [];
  const watch = async (): Promise<void> => {
    while (timesMs.length <= REPAINTS) {
      timesMs.push(await new Promise<number>(requestAnimationFrame));
    }
  };
  const wait = new Promise((resolve) => setTimeout(resolve, LONGEST_MS));
  await Promise.race([watch(), wait]);
  return timesMs.slice(1).map((timeMs, index) => timeMs - (timesMs[index] ?? timeMs));
}
