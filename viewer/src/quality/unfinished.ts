/**
 * Keeps the page from drawing faster than the graphics card does (#71).
 *
 * WebGPU takes as many pictures as it is given. If the card is slower than the page, each waits longer
 * than the one before, and what is seen falls further and further behind.
 */

/** More pictures at once would only add to the wait. Fewer would let the card run dry. */
const MOST_UNFINISHED = 3;

/** Tells when the graphics card has done all it was given so far. */
type Done = () => Promise<unknown>;

/** The part of a WebGPU device that three.js's type declarations leave out. */
interface Device {
  readonly queue: { readonly onSubmittedWorkDone: Done };
}

function isDevice(device: unknown): device is Device {
  return typeof device === 'object' && device !== null && 'queue' in device;
}

/** How to tell for three.js's `backend`; none for WebGL2, where browsers wait by themselves. */
export function doneOf(backend: object): Done | undefined {
  if (!('device' in backend) || !isDevice(backend.device)) {
    return undefined;
  }
  const { queue } = backend.device;
  return async () => queue.onSubmittedWorkDone();
}

/** Counts the pictures that the graphics card has yet to finish. */
export class Unfinished {
  readonly #done: Done | undefined;
  #pictures = 0;

  constructor(done: Done | undefined) {
    this.#done = done;
  }

  /** Whether another picture would only wait. */
  get isFull(): boolean {
    return this.#pictures >= MOST_UNFINISHED;
  }

  /** A picture has just been given to the graphics card. */
  add(): void {
    if (this.#done === undefined) {
      return;
    }
    this.#pictures += 1;
    this.#done()
      .catch(() => {
        // The graphics card is lost, which the picture itself reports: nothing is left to wait for.
      })
      .finally(() => {
        this.#pictures -= 1;
      });
  }
}
