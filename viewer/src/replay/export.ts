/**
 * Films a flight, picture by picture (#70).
 *
 * Each picture is of the exact moment it will be shown at, however long it takes to draw, so a slow computer
 * makes the same film as a fast one, and none is left out.
 */
import { FilmEncoder } from './encoder.ts';
import type { Format } from './encoder.ts';
import { webm } from './webm.ts';

/** A flight, flown to its end. */
export interface Run {
  readonly lengthMs: number;
  /** Draws the flight at `flightMs`, in the picture that is shown `filmMs` after the film's first. */
  readonly draw: (flightMs: number, filmMs: number) => void;
}

/** A flight that can be filmed. */
export interface Stage extends Run {
  readonly canvas: HTMLCanvasElement;
  /** What the film says of the flight. */
  readonly tags: Readonly<Record<string, string>>;
}

/** What to film with, and who watches. */
export interface Order {
  readonly format: Format;
  /** Stops the film when it is aborted. */
  readonly signal: AbortSignal;
  /** Called after each picture. */
  readonly progress: (taken: number, total: number) => void;
}

/** Before the first picture, so that everything has come and the edges have settled. */
const WARM_UP = 40;

/** How many pictures a film of `lengthMs` has: one at its start, and the last at its end or just before it. */
export function framesIn(lengthMs: number, framesPerSecond: number): number {
  // A length that is a whole number of pictures must not lose the last one to rounding.
  return Math.floor((lengthMs * framesPerSecond) / 1000 + 1e-9) + 1;
}

/** What takes the pictures. */
export interface Taker {
  /** Waits until there is room for another picture. */
  readonly ready: () => Promise<void>;
  /** Takes what has just been drawn. */
  readonly take: () => void;
}

/** Draws every picture of the film in turn and has `taker` take it. `repaint` waits for the browser. */
export async function shoot(
  run: Run,
  order: Order,
  taker: Taker,
  repaint: () => Promise<void>,
): Promise<number> {
  const { framesPerSecond } = order.format;
  const total = framesIn(run.lengthMs, framesPerSecond);
  for (let frame = -WARM_UP; frame < total; frame += 1) {
    await repaint();
    await taker.ready();
    order.signal.throwIfAborted();
    const filmMs = (1000 * frame) / framesPerSecond;
    run.draw(Math.max(filmMs, 0), filmMs);
    if (frame >= 0) {
      taker.take();
      order.progress(frame + 1, total);
    }
  }
  return total;
}

/** three.js moves its own clock on, on which shadows wait, when the browser gets ready to repaint. */
async function repainted(): Promise<void> {
  await new Promise(requestAnimationFrame);
}

/** Films all of a flight. Rejects with the signal's reason if it is stopped. */
export async function exportVideo(stage: Stage, order: Order): Promise<Blob> {
  const { framesPerSecond, width, height } = order.format;
  const encoder = await FilmEncoder.start(order.format, stage.canvas);
  try {
    const total = await shoot(stage, order, encoder, repainted);
    const chunks = await encoder.finish();
    const durationMs = (1000 * total) / framesPerSecond;
    const { codec } = encoder;
    return webm({ codec, width, height, framesPerSecond, durationMs, tags: stage.tags }, chunks);
  } finally {
    encoder.drop();
  }
}
