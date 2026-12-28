/**
 * Finds how many points a picture may have for the graphics card to keep up (#71).
 *
 * It goes by nothing but how long pictures take from one to the next, since few browsers tell what a graphics
 * card does. So it can't see how much is left once a picture is ready for each repaint: it tries more points after a
 * while, and waits longer before the next try each time that was too much.
 */

/** Pictures a second that are smooth enough, even where a screen can show more. */
const ENOUGH_PER_S = 60;
/** So much longer than its share a picture may take, for one that comes late now and then. */
const LATE = 1.15;
/** Pictures are judged together over so long, or twice that if there are only a few. */
const WINDOW_MS = 1000;
const FEW = 6;
/** As many as it takes to leave out the slowest. */
const FEWEST = 2;
/** Of each so many pictures, the slowest is left out: a pause of the browser's says nothing of the card. */
const OUTLIER_IN = 15;
/** After a change, new pictures have to be set up first, which takes a moment. */
const SETTLE_MS = 300;
/** Points across and down, as shares of all there are. */
const SHARES = [1, 0.85, 0.72, 0.61, 0.52] as const;
/** Good windows before more points are tried: at first, and at most. */
const FIRST_PATIENCE = 4;
const MOST_PATIENCE = 64;
/** Windows that have to be too slow, with the fewest points, before the pacer gives up. */
const HOPELESS_AFTER = 2;
/** Fewer points must save at least so much of a picture's time, or they are not what it takes. */
const WORTHWHILE = 0.9;

/** No screen in use is slower. What seems to be is a computer that is busy as the page starts. */
const SLOWEST_SCREEN_MS = 1000 / 29;
/** Fewer times than this say nothing of the screen. */
const FEWEST_INTERVALS = 8;

/** How long a picture of the screen's lasts, from the times between some of them, in milliseconds. */
export function screenPeriodMs(intervals: readonly number[]): number | undefined {
  if (intervals.length < FEWEST_INTERVALS) {
    return undefined;
  }
  // While the page starts, many come late, but none early.
  const early = intervals.toSorted((one, other) => one - other)[Math.floor(intervals.length / 4)];
  return early === undefined || early > SLOWEST_SCREEN_MS ? undefined : early;
}

/** The mean of `times` without the slowest few. */
function usualMs(times: readonly number[]): number {
  const kept = times
    .toSorted((one, other) => one - other)
    .slice(0, times.length - Math.ceil(times.length / OUTLIER_IN));
  return kept.reduce((sum, time) => sum + time, 0) / kept.length;
}

export class Pacer {
  readonly #targetMs: number;
  /** The shares that may be used, the greatest first. */
  readonly #shares: readonly number[];
  #at = 0;
  #times: number[] = [];
  #lengthMs = 0;
  #settlingMs = SETTLE_MS;
  #goodWindows = 0;
  #patience = FIRST_PATIENCE;
  /** The last change was to more points. */
  #isTrying = false;
  #hopelessWindows = 0;
  /** What a picture took with all of its points. */
  #wholeMs: number | undefined;
  #hasGivenUp = false;

  /**
   * For a screen that shows a picture every `periodMs`, if that is known. `least` is the smallest share of the
   * points across that still looks right.
   */
  constructor(periodMs: number | undefined, least: number) {
    this.#targetMs = LATE * Math.max(periodMs ?? 0, 1000 / ENOUGH_PER_S);
    this.#shares = SHARES.filter((share) => share === 1 || share >= least);
  }

  /** The share of its points across and down that a picture should have now. */
  get share(): number {
    return this.#shares[this.#at] ?? 1;
  }

  /** Whether the card can't keep up with any number of points: another level of quality has to help. */
  get isHopeless(): boolean {
    return this.#hasGivenUp || this.#hopelessWindows >= HOPELESS_AFTER;
  }

  /** The last picture came `intervalMs` after the one before. */
  took(intervalMs: number): void {
    if (this.#settlingMs > 0) {
      this.#settlingMs -= intervalMs;
      return;
    }
    this.#times.push(intervalMs);
    this.#lengthMs += intervalMs;
    const count = this.#times.length;
    if (this.#lengthMs >= (count < FEW ? 2 * WINDOW_MS : WINDOW_MS) && count >= FEWEST) {
      const meanMs = usualMs(this.#times);
      this.#forget();
      this.#judge(meanMs);
    }
  }

  /** The pictures that follow have nothing to do with those before: the flight stood still. */
  pause(): void {
    this.#forget();
    this.#settlingMs = SETTLE_MS;
  }

  #forget(): void {
    this.#times = [];
    this.#lengthMs = 0;
  }

  #judge(meanMs: number): void {
    if (this.#hasGivenUp) {
      return;
    }
    if (this.#at === 0) {
      this.#wholeMs = meanMs;
    }
    if (meanMs > this.#targetMs) {
      this.#goodWindows = 0;
      this.#less(meanMs);
    } else {
      this.#hopelessWindows = 0;
      this.#more();
    }
  }

  /** Takes away as many points as it needs: the time goes with their number. */
  #less(meanMs: number): void {
    const last = this.#shares.length - 1;
    if (this.#at === last) {
      this.#hopelessWindows += 1;
      this.#endIfUseless(meanMs);
      return;
    }
    if (this.#isTrying) {
      this.#patience = Math.min(2 * this.#patience, MOST_PATIENCE);
    }
    const wanted = this.share * Math.sqrt(this.#targetMs / meanMs);
    const fitting = this.#shares.findIndex((share) => share <= wanted);
    this.#change(fitting === -1 ? last : Math.max(fitting, this.#at + 1), false);
  }

  /** If fewer points did not help, something else is slow, and the picture may as well be sharp. */
  #endIfUseless(meanMs: number): void {
    const isUseless = this.#wholeMs !== undefined && meanMs > WORTHWHILE * this.#wholeMs;
    if (this.#hopelessWindows >= HOPELESS_AFTER && isUseless) {
      this.#hasGivenUp = true;
      this.#at = 0;
    }
  }

  #more(): void {
    this.#goodWindows += 1;
    if (this.#goodWindows >= this.#patience && this.#at > 0) {
      this.#change(this.#at - 1, true);
    }
  }

  #change(at: number, isTrying: boolean): void {
    this.#at = at;
    this.#isTrying = isTrying;
    this.#goodWindows = 0;
    this.#settlingMs = SETTLE_MS;
  }
}
