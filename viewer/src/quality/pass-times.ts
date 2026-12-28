/** Which part of a picture each drawing pass belongs to, and what each part takes on average (#71). */
import type { PassSpan } from './pass-spans.ts';

/** What a part of the picture takes of the graphics card's time. */
export interface PassTime {
  readonly name: string;
  /** For each picture, on average, in milliseconds. What several parts take at once counts for one of them. */
  readonly gpuMs: number;
}

/** three.js's names for passes, without what stands in brackets behind them. */
const PARTS: Readonly<Record<string, string>> = {
  'Shadow Map': 'Shadows',
  'Output Color Transform': 'Output',
  'Render Pipeline': 'Output',
  AO: 'Occlusion',
  TRAA: 'Smoothing',
  Bloom: 'Glare',
  MotionBlur: 'Motion blur',
  MotionSquares: 'Motion blur',
  LensFocus: 'Focus',
  Straight: 'Output',
};
/** The part that a pass without a name belongs to: the scene itself. */
const SCENE = 'Scene';

/** The part of the picture that a pass called `name` draws, such as `Shadow Map [ ID: 5 ]`. */
export function partOf(name: string): string {
  const plain = name.replace(/ \[.*$/, '');
  return plain === '' ? SCENE : (PARTS[plain] ?? plain);
}

/** How long a pass kept the graphics card busy when nothing before it did. */
export interface PassShare {
  readonly pass: string;
  readonly gpuMs: number;
}

/**
 * Shares the graphics card's time among passes that it worked on at once. Each moment counts once, for the pass
 * that began first, so all shares together are the time that the card was busy.
 */
export class BusyTime {
  /** The time up to here has been shared. */
  #untilMs = Number.NEGATIVE_INFINITY;

  /** The shares of the passes of `spans`, which follow those of the last call. */
  share(spans: readonly PassSpan[]): readonly PassShare[] {
    // A pass without a time has its end before its start, or both at zero.
    const timed = spans
      .filter(({ startMs, endMs }) => startMs > 0 && endMs >= startMs)
      .toSorted((one, other) => one.startMs - other.startMs);
    if (timed.length > 0 && timed.every(({ endMs }) => endMs < this.#untilMs)) {
      // The card's clock began again.
      this.#untilMs = Number.NEGATIVE_INFINITY;
    }
    return timed.map(({ pass, startMs, endMs }) => {
      const gpuMs = Math.max(endMs - Math.max(startMs, this.#untilMs), 0);
      this.#untilMs = Math.max(this.#untilMs, endMs);
      return { pass, gpuMs };
    });
  }
}

/** Adds up passes until someone asks for the mean. */
export class PassTimes {
  readonly #totals = new Map<string, number>();
  #pictures = 0;

  /** Adds a pass of the part called `part` that kept the graphics card busy for `gpuMs`. */
  add(part: string, gpuMs: number): void {
    this.#totals.set(part, (this.#totals.get(part) ?? 0) + gpuMs);
  }

  /** Counts `count` pictures whose passes have been added. */
  count(count: number): void {
    this.#pictures += count;
  }

  /** What each part took since the last call, the longest first; empty if no picture was timed. */
  take(): readonly PassTime[] {
    const pictures = this.#pictures;
    const times = Array.from(this.#totals, ([name, total]) => ({ name, gpuMs: total / pictures }));
    this.#totals.clear();
    this.#pictures = 0;
    return pictures === 0 ? [] : times.toSorted((one, other) => other.gpuMs - one.gpuMs);
  }
}
