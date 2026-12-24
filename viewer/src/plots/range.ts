/** The part of a plot's axis to show, with round numbers at its ends (#40). */

export interface Range {
  readonly low: number;
  readonly high: number;
  /** From one line of the grid to the next. */
  readonly step: number;
}

/** What a plot's axis has to respect. */
export interface RangeLimits {
  /** Show at least this much, so that a steady value does not look like a restless one. */
  readonly leastSpan: number;
  /** Leave out what is below zero, unless a value is there: a braking motor gives current back. */
  readonly positive: boolean;
}

/** Steps between the lines of the grid, at the least. */
const STEPS = 3;
/** Show at least this part of a value, however steady it is. */
const LEAST_PART = 0.1;

/** The least of 1, 2, 5, 10, 20, 50 and so on, and of their tenths and hundredths, from `least`. */
export function roundStep(least: number): number {
  const power = 10 ** Math.floor(Math.log10(least));
  return ([1, 2, 5].find((digit) => digit * power >= least) ?? 10) * power;
}

/** The range to show for values from `low` to `high`. */
export function rangeFor(low: number, high: number, limits: RangeLimits): Range {
  const middle = (low + high) / 2;
  const span = Math.max(high - low, limits.leastSpan, Math.abs(middle) * LEAST_PART);
  const step = roundStep(span / STEPS);
  const bottom = Math.floor((middle - span / 2) / step) * step;
  return {
    low: limits.positive && low >= 0 ? Math.max(bottom, 0) : bottom,
    high: Math.ceil((middle + span / 2) / step) * step,
    step,
  };
}

/** The numbers beside the grid, from the lowest up, written with as many decimals as they need. */
export function ticks({ low, high, step }: Range): readonly { value: number; text: string }[] {
  const digits = Math.max(0, -Math.floor(Math.log10(step) + 1e-9));
  const count = Math.round((high - low) / step) + 1;
  return Array.from({ length: count }, (_, index) => {
    const value = low + index * step;
    // Without the minus sign that a zero can have.
    const text = value.toFixed(digits);
    return { value, text: Number(text) === 0 ? (0).toFixed(digits) : text };
  });
}
