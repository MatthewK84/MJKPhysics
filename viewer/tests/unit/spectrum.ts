/** The strength of each frequency in a sound, by Cooley and Tukey's fast Fourier transform (#69). */

/** Turns the pairs of `numbers`, as many as a power of 2, into their transform, in place and out of order. */
function transform(real: Float64Array, imaginary: Float64Array): void {
  for (let span = real.length / 2; span >= 1; span /= 2) {
    for (let start = 0; start < real.length; start += 1) {
      if (Math.floor(start / span) % 2 === 1) {
        continue;
      }
      const other = start + span;
      const angle = (-Math.PI * (start % span)) / span;
      const [a, b] = [real[start] ?? 0, imaginary[start] ?? 0];
      const [c, d] = [real[other] ?? 0, imaginary[other] ?? 0];
      real.set([a + c], start);
      imaginary.set([b + d], start);
      const [x, y] = [a - c, b - d];
      real.set([x * Math.cos(angle) - y * Math.sin(angle)], other);
      imaginary.set([x * Math.sin(angle) + y * Math.cos(angle)], other);
    }
  }
}

/** The place of the frequency that `transform` leaves at `index`: its bits the other way around. */
function reversed(index: number, bits: number): number {
  let place = 0;
  for (let bit = 0; bit < bits; bit += 1) {
    place |= ((index >> bit) & 1) << (bits - 1 - bit);
  }
  return place;
}

export interface Spectrum {
  /** The peak of a sine at each frequency from 0 up. */
  readonly peaks: Float64Array;
  readonly stepHz: number;
}

/** The spectrum of `sound`, whose length is a power of 2, through Hann's window. */
export function spectrumOf(sound: ArrayLike<number>, rate: number): Spectrum {
  const { length } = sound;
  const bits = Math.log2(length);
  const real = Float64Array.from(
    sound,
    (own, index) => own * (0.5 - 0.5 * Math.cos((2 * Math.PI * index) / length)),
  );
  const imaginary = new Float64Array(length);
  transform(real, imaginary);
  const peaks = Float64Array.from({ length: length / 2 }, (_, index) => {
    const place = reversed(index, bits);
    // Half of the strength is at the negative frequency, and the window takes half of the rest.
    return (4 * Math.hypot(real[place] ?? 0, imaginary[place] ?? 0)) / length;
  });
  return { peaks, stepHz: rate / length };
}

/** The strongest frequency between `low` and `high`, to a part of a step, and its peak. */
export function strongest(
  { peaks, stepHz }: Spectrum,
  low: number,
  high: number,
): { readonly hz: number; readonly peak: number } {
  const [first, last] = [Math.ceil(low / stepHz), Math.floor(high / stepHz)];
  let best = first;
  for (let index = first; index <= last; index += 1) {
    best = (peaks[index] ?? 0) > (peaks[best] ?? 0) ? index : best;
  }
  const [before, top, after] = [-1, 0, 1].map((step) => Math.log(peaks[best + step] ?? 1e-300));
  const [l, m, r] = [before ?? 0, top ?? 0, after ?? 0];
  const aside = (l - r) / (2 * (l - 2 * m + r));
  return { hz: (best + aside) * stepHz, peak: Math.exp(m - ((l - r) * aside) / 4) };
}
