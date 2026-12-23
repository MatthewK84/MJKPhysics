/**
 * Finds the first place two traces of a flight differ (#33).
 *
 * A trace is what `mjk trace` writes: one row for each tick, each the state's fingerprint and then
 * its fields. Every entry here is the 64 bits of its number, so the comparison is exact: it tells
 * 0 from −0, and the smallest change in a number is a difference.
 */

/** A trace as 64-bit words, row after row. */
export type Trace = BigUint64Array;

/** One entry of a row that differs. */
export interface Entry {
  readonly tick: number;
  /** The field's name; undefined for the fingerprint. */
  readonly field: string | undefined;
  readonly native: bigint;
  readonly browser: bigint;
}

/** Where two traces first differ. */
export type Difference =
  | {
      readonly kind: 'state';
      /** The first field to differ, if one does. */
      readonly field: Entry | undefined;
      /** The first fingerprint to differ, if one does. */
      readonly fingerprint: Entry | undefined;
    }
  | {
      /** One flight has more ticks; they agree as far as the shorter goes. */
      readonly kind: 'length';
      readonly nativeTicks: number;
      readonly browserTicks: number;
    };

/** The first entry that differs among the fingerprints, or else among the fields. */
function firstEntry(
  native: Trace,
  browser: Trace,
  fields: readonly string[],
  among: 'fingerprints' | 'fields',
): Entry | undefined {
  const width = fields.length + 1;
  const index = native.findIndex(
    (word, place) =>
      place < browser.length &&
      word !== browser[place] &&
      (place % width === 0) === (among === 'fingerprints'),
  );
  const here = native[index];
  const there = browser[index];
  if (here === undefined || there === undefined) {
    return undefined;
  }
  return {
    tick: Math.floor(index / width),
    field: fields[(index % width) - 1],
    native: here,
    browser: there,
  };
}

/** Where `native` and `browser` first differ, or undefined if they are the same to the bit. */
export function firstDifference(
  native: Trace,
  browser: Trace,
  fields: readonly string[],
): Difference | undefined {
  const field = firstEntry(native, browser, fields, 'fields');
  const fingerprint = firstEntry(native, browser, fields, 'fingerprints');
  if (field !== undefined || fingerprint !== undefined) {
    return { kind: 'state', field, fingerprint };
  }
  if (native.length === browser.length) {
    return undefined;
  }
  const ticks = (trace: Trace): number => trace.length / (fields.length + 1) - 1;
  return { kind: 'length', nativeTicks: ticks(native), browserTicks: ticks(browser) };
}

/** The number whose 64 bits are `bits`. */
function numberOf(bits: bigint): number {
  const view = new DataView(new ArrayBuffer(8));
  view.setBigUint64(0, bits);
  return view.getFloat64(0);
}

/** A number in the fewest digits that tell it from its neighbors; `String` drops the sign of −0. */
function shown(bits: bigint): string {
  const value = numberOf(bits);
  return Object.is(value, -0) ? '-0' : String(value);
}

/** What `entry` is in each build, on one line. */
function describeEntry(entry: Entry): string {
  const show = (bits: bigint): string =>
    entry.field === undefined ? bits.toString(16).padStart(16, '0') : shown(bits);
  const name = entry.field ?? 'the fingerprint';
  return `tick ${String(entry.tick)}: ${name} is ${show(entry.native)} natively and ${show(entry.browser)} in WebAssembly`;
}

/** The first tick and quantity that differ, in words. */
export function describeDifference(difference: Difference): string {
  if (difference.kind === 'length') {
    const { nativeTicks, browserTicks } = difference;
    return `the flight lasts ${String(nativeTicks)} ticks natively and ${String(browserTicks)} in WebAssembly`;
  }
  const { field, fingerprint } = difference;
  if (fingerprint === undefined || (field !== undefined && field.tick <= fingerprint.tick)) {
    return field === undefined ? 'nothing differs' : describeEntry(field);
  }
  const hidden = `${describeEntry(fingerprint)}, in state that is not a field`;
  return field === undefined
    ? `${hidden}; no field differs later`
    : `${hidden}; the first field to follow is at ${describeEntry(field)}`;
}
