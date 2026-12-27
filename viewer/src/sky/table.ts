/** Colors worked out for a grid of places, and guessed in between. */
import type { Channel, Rgb } from './color.ts';

export class Table {
  readonly width: number;
  readonly height: number;
  /** Row by row, three numbers for each place. */
  readonly #values: Float64Array;

  /** Fills the table with what `colorAt` gives for each place, both from 0 to 1. */
  constructor(width: number, height: number, colorAt: (across: number, down: number) => Rgb) {
    this.width = width;
    this.height = height;
    this.#values = new Float64Array(3 * width * height);
    for (let row = 0; row < height; row += 1) {
      for (let column = 0; column < width; column += 1) {
        const color = colorAt(column / (width - 1), row / (height - 1));
        this.#values.set(color, 3 * (row * width + column));
      }
    }
  }

  /** One part of the color at a place, from 0 to 1 across and down. */
  at(across: number, down: number, channel: Channel): number {
    const x = Math.min(Math.max(across, 0), 1) * (this.width - 1);
    const y = Math.min(Math.max(down, 0), 1) * (this.height - 1);
    const [column, row] = [
      Math.min(Math.floor(x), this.width - 2),
      Math.min(Math.floor(y), this.height - 2),
    ];
    const [right, below] = [x - column, y - row];
    const first = 3 * (row * this.width + column) + channel;
    const next = first + 3 * this.width;
    const values = this.#values;
    const upper = (values[first] ?? 0) * (1 - right) + (values[first + 3] ?? 0) * right;
    const lower = (values[next] ?? 0) * (1 - right) + (values[next + 3] ?? 0) * right;
    return upper * (1 - below) + lower * below;
  }
}
