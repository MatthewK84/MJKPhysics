/** Reads the numbers of a picture on a canvas. */

export const WIDTH = 480;
export const HEIGHT = 320;

/** The levels of red, green, blue and alpha, from 0 to 255, of each point on `canvas`. */
export function levels(canvas: HTMLCanvasElement): Uint8ClampedArray {
  const { width, height } = canvas;
  const copy = new OffscreenCanvas(width, height).getContext('2d');
  if (copy === null) {
    throw new Error('no 2D canvas');
  }
  copy.drawImage(canvas, 0, 0);
  return copy.getImageData(0, 0, width, height).data;
}

/** Linear luminance from 0 to 1 of each point of the picture on `canvas`, row by row. */
export function luminances(canvas: HTMLCanvasElement): Float64Array {
  const data = levels(canvas);
  const linear = (index: number): number => {
    const value = (data[index] ?? 0) / 255;
    return value <= 0.04045 ? value / 12.92 : ((value + 0.055) / 1.055) ** 2.4;
  };
  return Float64Array.from(
    { length: WIDTH * HEIGHT },
    (_, point) =>
      0.2126 * linear(4 * point) + 0.7152 * linear(4 * point + 1) + 0.0722 * linear(4 * point + 2),
  );
}
