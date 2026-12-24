/** Where a flight has been, or was told to be, as a line in the scene (#41). */
import { Group, Line2NodeMaterial } from 'three/webgpu';
import type { Color, InterleavedBufferAttribute } from 'three/webgpu';
import { LineSegments2 } from 'three/addons/lines/webgpu/LineSegments2.js';
import { LineSegmentsGeometry } from 'three/addons/lines/LineSegmentsGeometry.js';

import { toRenderPosition } from '../frames.ts';
import type { NedVector } from '../frames.ts';
import type { History } from '../time/history.ts';
import { vectorAt } from './columns.ts';
import type { Triple } from './columns.ts';

/** One piece of the line for every fourth row: 32 ms, 6 cm at 2 m/s. */
export const SLOTS_EACH = 4;
/** Two ends of three numbers. */
const NUMBERS_EACH = 6;
/** A piece so far down that no camera sees it, for one that is not to be drawn. */
const NOWHERE = [0, -1e7, 0, 1, -1e7, 0];
/** Widths in points of the page. */
const WIDTH_PX = 2;
const EDGE_PX = 1;

/** How a trail is drawn. */
export interface TrailStyle {
  readonly color: Color;
  readonly edge: Color;
  /** The length of a dash and of a gap, in meters; none for a whole line. */
  readonly dashM: number | undefined;
}

/**
 * The pieces of a trail, from the start to one moment.
 *
 * A piece is written once, as time goes on. Going back forgets what comes after, because a pilot may
 * take over there and fly something else.
 */
export class Pieces {
  readonly numbers: Float32Array;
  readonly #at: Triple;
  readonly #dashM: number | undefined;
  /** How far along the line each piece starts. */
  readonly #along: Float64Array;
  #written = 0;

  constructor(slots: number, at: Triple, dashM: number | undefined) {
    const most = Math.ceil(slots / SLOTS_EACH) + 1;
    this.numbers = new Float32Array(most * NUMBERS_EACH);
    this.#along = new Float64Array(most + 1);
    this.#at = at;
    this.#dashM = dashM;
  }

  /** Draws up to `endMs`, where the line ends at `tip`. Returns the first and last piece changed. */
  read(history: History, endMs: number, tip: NedVector): readonly [first: number, last: number] {
    const last = Math.floor(history.slotOf(endMs) / SLOTS_EACH);
    const first = Math.min(this.#written, last);
    for (let piece = first; piece < last; piece += 1) {
      this.#write(piece, this.#point(history, piece), this.#point(history, piece + 1));
    }
    this.#write(last, this.#point(history, last), tip);
    // The last piece moves with the vehicle, so it is written again.
    this.#written = last;
    return [first, last];
  }

  #point(history: History, piece: number): NedVector {
    const row = history.row(piece * SLOTS_EACH);
    return row === undefined ? [Number.NaN, Number.NaN, Number.NaN] : vectorAt(row, this.#at);
  }

  #write(piece: number, from: NedVector, to: NedVector): void {
    const length = Math.hypot(to[0] - from[0], to[1] - from[1], to[2] - from[2]);
    const along = this.#along[piece] ?? 0;
    this.#along[piece + 1] = along + (Number.isNaN(length) ? 0 : length);
    const gap = this.#dashM !== undefined && Math.floor(along / this.#dashM) % 2 === 1;
    if (gap || Number.isNaN(length)) {
      this.numbers.set(NOWHERE, piece * NUMBERS_EACH);
      return;
    }
    this.numbers.set(toRenderPosition(from), piece * NUMBERS_EACH);
    this.numbers.set(toRenderPosition(to), piece * NUMBERS_EACH + 3);
  }
}

function lineOf(shape: LineSegmentsGeometry, color: Color, widthPx: number): LineSegments2 {
  const material = new Line2NodeMaterial({ linewidth: widthPx });
  material.color.copy(color);
  material.depthTest = false;
  material.depthWrite = false;
  material.transparent = true;
  material.fog = false;
  const line = new LineSegments2(shape, material);
  line.frustumCulled = false;
  return line;
}

export class Trail {
  readonly group = new Group();
  readonly #pieces: Pieces;
  readonly #shape = new LineSegmentsGeometry();

  /** Room for a flight with this many `slots` in its history, whose rows have the points `at`. */
  constructor(slots: number, at: Triple, { color, edge, dashM }: TrailStyle) {
    this.#pieces = new Pieces(slots, at, dashM);
    this.#shape.setPositions(this.#pieces.numbers);
    const around = lineOf(this.#shape, edge, WIDTH_PX + 2 * EDGE_PX);
    const line = lineOf(this.#shape, color, WIDTH_PX);
    around.renderOrder = 0;
    line.renderOrder = 1;
    this.group.add(around, line);
  }

  /** Draws the flight up to `endMs`, where the line ends at `tip`. */
  show(history: History, endMs: number, tip: NedVector): void {
    const [first, last] = this.#pieces.read(history, endMs, tip);
    this.#shape.instanceCount = last + 1;
    const { data } = this.#shape.getAttribute('instanceStart') as InterleavedBufferAttribute;
    data.clearUpdateRanges();
    data.addUpdateRange(first * NUMBERS_EACH, (last + 1 - first) * NUMBERS_EACH);
    data.needsUpdate = true;
  }

  dispose(): void {
    this.#shape.dispose();
  }
}
