/** Learning how far a device's sticks travel: once at rest, then moved to all their ends. */
import { stickEntries, withStick } from './settings.ts';
import type { PilotSettings } from './settings.ts';

/** The least travel to each side that counts as having moved a stick to its ends. */
const LEAST_TRAVEL = 0.3;

/** Watches a device's axes from the moment its sticks were at rest. */
export class Calibration {
  readonly #centers: readonly number[];
  #lows: readonly number[];
  #highs: readonly number[];

  /** Starts with every stick at rest, at `axes`. */
  constructor(axes: readonly number[]) {
    this.#centers = [...axes];
    this.#lows = this.#centers;
    this.#highs = this.#centers;
  }

  /** Takes the axes as they are now. */
  watch(axes: readonly number[]): void {
    const now = (index: number): number => axes[index] ?? 0;
    this.#lows = this.#lows.map((low, index) => Math.min(low, now(index)));
    this.#highs = this.#highs.map((high, index) => Math.max(high, now(index)));
  }

  /**
   * `settings` with the travel that was seen. Throws, naming the sticks, if any was not moved to
   * both ends.
   */
  finish(settings: PilotSettings): PilotSettings {
    const still = stickEntries(settings).filter(([, { axis }]) => !this.#moved(axis));
    if (still.length > 0) {
      const names = still.map(([name]) => name).join(', ');
      throw new Error(`Not moved to both ends: ${names}.`);
    }
    return stickEntries(settings).reduce(
      (changed, [name, { axis }]) =>
        withStick(changed, name, {
          low: this.#lows[axis] ?? -1,
          center: this.#centers[axis] ?? 0,
          high: this.#highs[axis] ?? 1,
        }),
      settings,
    );
  }

  #moved(axis: number): boolean {
    const center = this.#centers[axis];
    const [low, high] = [this.#lows[axis], this.#highs[axis]];
    if (center === undefined || low === undefined || high === undefined) {
      return false;
    }
    return center - low >= LEAST_TRAVEL && high - center >= LEAST_TRAVEL;
  }
}
