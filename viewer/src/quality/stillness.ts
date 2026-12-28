/** Tells when another picture would be like the one before, so that it need not be drawn (#71). */
export class Stillness {
  readonly #pictures: number;
  #last: readonly number[] = [];
  #alike = 0;

  /** After `pictures` that are alike no more are needed. */
  constructor(pictures: number) {
    this.#pictures = pictures;
  }

  /** Takes the numbers that the next picture follows from. Says whether enough like it were drawn. */
  isStill(numbers: readonly number[]): boolean {
    const isSame =
      numbers.length === this.#last.length &&
      numbers.every((value, index) => Object.is(value, this.#last[index]));
    this.#last = numbers;
    this.#alike = isSame ? this.#alike + 1 : 0;
    return this.#alike >= this.#pictures;
  }

  /** Something else than those numbers has changed. */
  stir(): void {
    this.#alike = 0;
    this.#last = [];
  }
}
