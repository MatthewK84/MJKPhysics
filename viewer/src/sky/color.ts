/** Colors as linear red, green and blue. */

export type Rgb = readonly [red: number, green: number, blue: number];
/** One of the three. */
export type Channel = 0 | 1 | 2;

/** The color whose parts `of` gives. */
export function colorOf(of: (channel: Channel) => number): Rgb {
  return [of(0), of(1), of(2)];
}

/** The luminance of a color, green counting most. */
export function luminance([red, green, blue]: Rgb): number {
  return 0.2126 * red + 0.7152 * green + 0.0722 * blue;
}
