/** What a person does with the pointer and the keys, collected from one picture to the next. */
import type { Steering } from './view.ts';

/** The angle that dragging by one pixel turns by, in radians. */
const RAD_PER_PIXEL = 0.005;
/** How much one pixel of the wheel zooms, as a logarithm. */
const ZOOM_PER_PIXEL = 0.001;
/** Pixels in a line and in a page, for a wheel that counts those. */
const WHEEL_PIXELS = [1, 16, 400] as const;

/** Keys by their place on the keyboard, whatever is printed on them, and the way each moves. */
const WAYS: ReadonlyMap<string, readonly [right: number, up: number, ahead: number]> = new Map([
  ['KeyW', [0, 0, 1]],
  ['KeyS', [0, 0, -1]],
  ['KeyD', [1, 0, 0]],
  ['KeyA', [-1, 0, 0]],
  ['KeyE', [0, 1, 0]],
  ['KeyQ', [0, -1, 0]],
]);

/** The way that the `held` keys move, each axis from -1 to 1. */
export function wayOf(held: ReadonlySet<string>): Steering['move'] {
  const ways = [...held].map((code) => WAYS.get(code) ?? ([0, 0, 0] as const));
  const along = (axis: 0 | 1 | 2): number => ways.reduce((sum, way) => sum + way[axis], 0);
  return [along(0), along(1), along(2)];
}

/** Listens to the pointer on a canvas, and to the page's keys. */
export class CameraInput {
  readonly #held = new Set<string>();
  #drag: readonly [number, number] = [0, 0];
  #zoom = 0;

  constructor(canvas: HTMLCanvasElement) {
    canvas.addEventListener('pointerdown', (event) => {
      canvas.setPointerCapture(event.pointerId);
    });
    canvas.addEventListener('pointermove', (event) => {
      if (canvas.hasPointerCapture(event.pointerId)) {
        const [right, down] = this.#drag;
        this.#drag = [right + event.movementX, down + event.movementY];
      }
    });
    canvas.addEventListener(
      'wheel',
      (event) => {
        event.preventDefault();
        this.#zoom += event.deltaY * (WHEEL_PIXELS[event.deltaMode] ?? 1);
      },
      { passive: false },
    );
    this.#listenToKeys();
  }

  /** What was done since the last call. */
  take(): Steering {
    const [right, down] = this.#drag;
    const zoom = this.#zoom * ZOOM_PER_PIXEL;
    this.#drag = [0, 0];
    this.#zoom = 0;
    return {
      drag: [right * RAD_PER_PIXEL, down * RAD_PER_PIXEL],
      zoom,
      move: wayOf(this.#held),
    };
  }

  #listenToKeys(): void {
    addEventListener('keydown', (event) => {
      if (WAYS.has(event.code) && !event.ctrlKey && !event.metaKey && !event.altKey) {
        this.#held.add(event.code);
      }
    });
    addEventListener('keyup', (event) => {
      this.#held.delete(event.code);
    });
    // A key let go while another window has the keyboard is never reported.
    addEventListener('blur', () => {
      this.#held.clear();
    });
  }
}
