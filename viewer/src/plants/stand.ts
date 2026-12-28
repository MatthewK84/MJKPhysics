/** Which plants are drawn in a picture, and how (#63): the near ones whole, those farther off as pictures. */
import { Box3, Vector3 } from 'three/webgpu';
import type { Frustum } from 'three/webgpu';

import { SQUARE_M, plantsIn } from './woods.ts';
import type { Growing, Plant, PlantKind } from './woods.ts';

/** How far plants are drawn, in meters. */
export interface TreeQuality {
  /** Whole, with branches that move. */
  readonly wholeM: number;
  /** At all. Beyond, the ground's color is that of the woods. */
  readonly reachM: number;
}

/** From where to where a plant goes over from one drawing to the other, in parts of the distance. */
export const GOES_OVER = 0.85;
/** The tallest plant and the widest branch, in meters. */
const TALLEST_M = 15;
const WIDEST_M = 4;
/** A square with its plants. */
interface Square {
  readonly box: Box3;
  readonly plants: readonly Plant[];
}

type Lists = Record<'whole' | 'flat', Plant[]>;

/** The plants to draw. */
export type Shown = Readonly<
  Record<PlantKind, Readonly<Record<'whole' | 'flat', readonly Plant[]>>>
>;

export class Stand {
  readonly #ground: Growing;
  readonly #quality: TreeQuality;
  /** The squares looked at so far. */
  readonly #squares = new Map<string, Square>();

  constructor(ground: Growing, quality: TreeQuality) {
    this.#ground = ground;
    this.#quality = quality;
  }

  #square(row: number, column: number): Square {
    const name = `${String(row)} ${String(column)}`;
    const known = this.#squares.get(name);
    if (known !== undefined) {
      return known;
    }
    const plants = plantsIn(this.#ground, row, column);
    const heights = plants.map(({ groundM }) => groundM);
    const [west, north] = [column * SQUARE_M, (row + 1) * SQUARE_M];
    const box = new Box3(
      new Vector3(west - WIDEST_M, Math.min(...heights), -north - WIDEST_M),
      new Vector3(
        west + SQUARE_M + WIDEST_M,
        Math.max(...heights) + TALLEST_M,
        SQUARE_M - north + WIDEST_M,
      ),
    );
    const made = { box, plants };
    this.#squares.set(name, made);
    return made;
  }

  /** The squares with plants that may be nearer to `eye` than plants are drawn. */
  #around(eye: Vector3): readonly Square[] {
    const { reachM } = this.#quality;
    const span = Math.ceil(reachM / SQUARE_M);
    const [atRow, atColumn] = [Math.floor(-eye.z / SQUARE_M), Math.floor(eye.x / SQUARE_M)];
    const line = Array.from({ length: 2 * span + 1 }, (_, index) => index - span);
    return line
      .flatMap((up) => line.map((right) => [up, right] as const))
      .filter(([up, right]) => (Math.hypot(up, right) - Math.SQRT2) * SQUARE_M < reachM)
      .map(([up, right]) => this.#square(atRow + up, atColumn + right))
      .filter(({ plants }) => plants.length > 0);
  }

  /** The plants to draw from `eye`. Whole ones are there even out of sight, for their shadows. */
  shown(eye: Vector3, seen: Frustum): Shown {
    const { wholeM, reachM } = this.#quality;
    const lists = (): Lists => ({ whole: [], flat: [] });
    const shown: Record<PlantKind, Lists> = { pine: lists(), shrub: lists() };
    for (const { box, plants } of this.#around(eye)) {
      const nearestM = box.distanceToPoint(eye);
      const farthestM = nearestM + box.getSize(new Vector3()).length();
      const isFlat = farthestM > wholeM * GOES_OVER && nearestM < reachM && seen.intersectsBox(box);
      for (const plant of plants) {
        if (nearestM < wholeM) {
          shown[plant.kind].whole.push(plant);
        }
        if (isFlat) {
          shown[plant.kind].flat.push(plant);
        }
      }
    }
    return shown;
  }
}
