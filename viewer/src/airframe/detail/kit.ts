/** Places on a frame, in millimeters of the aircraft it is modeled on, about its body's center. */
import type { NedVector } from '../../frames.ts';
import { block } from '../solids.ts';
import type { Box } from '../shape.ts';
import type { PlanPoint, Sheet } from './solids.ts';
import { drum, plate, roundedBlock } from './solids.ts';
import type { BufferGeometry } from 'three/webgpu';

const UP: NedVector = [0, 0, -1];

/** A sheet of the kit, in millimeters. */
export type KitSheet = Required<Omit<Sheet, 'thicknessM' | 'edgeM'>> & {
  readonly thickness: number;
};

/** Turns the kit's millimeters into places on a vehicle. */
export class Kit {
  readonly #center: NedVector;
  /** Meters on the vehicle for a millimeter of the kit. */
  readonly #scale: number;

  constructor(center: NedVector, scale: number) {
    this.#center = center;
    this.#scale = scale / 1000;
  }

  length(millimeters: number): number {
    return millimeters * this.#scale;
  }

  at(forward: number, right: number, down: number): NedVector {
    const [x, y, z] = this.#center;
    return [x + this.length(forward), y + this.length(right), z + this.length(down)];
  }

  #box(center: NedVector, [length, width, height]: NedVector): Box {
    return {
      center: this.at(...center),
      size: [this.length(length), this.length(width), this.length(height)],
    };
  }

  /** A box around `center`, all in millimeters. */
  box(center: NedVector, size: NedVector): BufferGeometry {
    return block(this.#box(center, size));
  }

  /** A box with corners of radius `corner` and its edges broken. */
  rounded(center: NedVector, size: NedVector, corner: number, edge = 0.5): BufferGeometry {
    return roundedBlock(this.#box(center, size), this.length(corner), this.length(edge));
  }

  /** An upright drum with its foot at `foot`. */
  post(foot: NedVector, height: number, radius: number, segments = 12): BufferGeometry {
    return drum(this.at(...foot), UP, this.length(height), this.length(radius), segments);
  }

  sheet({ outline, holes, down, thickness }: KitSheet): BufferGeometry {
    const own = (points: readonly PlanPoint[]): readonly PlanPoint[] =>
      points.map(([forward, right]): PlanPoint => {
        const [x, y] = this.at(forward, right, 0);
        return [x, y];
      });
    return plate({
      outline: own(outline),
      holes: holes.map(own),
      down: this.at(0, 0, down)[2],
      thicknessM: this.length(thickness),
      edgeM: this.length(0.15 * thickness),
    });
  }
}

/** `points` in each of the four corners of the frame. */
export function inCorners(points: readonly PlanPoint[]): readonly PlanPoint[] {
  return [1, -1].flatMap((ahead) =>
    [1, -1].flatMap((beside) =>
      points.map(([forward, right]): PlanPoint => [ahead * forward, beside * right]),
    ),
  );
}
