/** Which part of a picture each drawing pass belongs to, and what each part takes on average (#71). */

/** What a part of the picture takes of the graphics card's time. */
export interface PassTime {
  readonly name: string;
  /** For each picture, on average, in milliseconds. */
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

/** Adds up passes until someone asks for the mean. */
export class PassTimes {
  readonly #totals = new Map<string, number>();
  #pictures = 0;

  /** Adds a pass of the part called `part` that took `gpuMs`. */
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
