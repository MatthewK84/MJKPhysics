/**
 * Where trees and shrubs stand (#63). Each belongs to one cell of a grid over the ground, and what
 * grows in a cell follows from its number and the ground there, so it is always the same.
 *
 * Trees stand where the ground is drawn as woods, and a few alone in the grass. The engine does not know
 * them: around the start there are none, so that a flight does not pass through one.
 */
import { besideM } from '../ground/marks.ts';
import type { GroundHeight } from '../terrain/land.ts';
import { smoothStep } from '../terrain/land.ts';

export type PlantKind = 'pine' | 'shrub';

/** One that stands somewhere. */
export interface Plant {
  readonly kind: PlantKind;
  readonly northM: number;
  readonly eastM: number;
  /** The ground it stands on, in meters above the start. */
  readonly groundM: number;
  readonly heightM: number;
  /** Which way it is turned, in radians. */
  readonly turnRad: number;
}

/** The ground that plants grow on. */
export interface Growing {
  readonly heightM: GroundHeight;
  /** Patches of a size around 0 at a place, as the ground is painted with. */
  readonly patchAt: (sizeM: number, northM: number, eastM: number) => number;
  /** Whether there are an apron and a runway. */
  readonly isPaved: boolean;
}

/** The sides of a cell and of a square of cells, in meters. */
const CELL_M = 6;
export const SQUARE_CELLS = 12;
export const SQUARE_M = CELL_M * SQUARE_CELLS;

/** From the start to the first tree and to the first shrub, in meters. */
const CLEAR_M = { pine: 80, shrub: 30 } as const;
/** From what is paved to the first plant. */
const BESIDE_M = 8;
/** Where aircraft take off and land, no tree stands: this far to the west, the east, and north or south. */
const APPROACH_M = { west: 30, east: 80, along: 600 } as const;
/** The share of cells with a tree in the thickest woods, and with one alone in the grass. */
const TREES = { woods: 0.85, alone: 0.004 } as const;
/** The same for shrubs, at the edge of woods and in the patches where they grow. */
const SHRUBS = { woods: 0.12, patch: 0.22 } as const;
/** From the lowest to the highest, in meters. */
const HEIGHTS_M = { pine: [5, 14], shrub: [0.6, 1.8] } as const;

/** A number from 0 to 1 for the `which`-th question about a cell. */
function chance(row: number, column: number, which: number): number {
  let mixed = Math.imul(row, 73856093) ^ Math.imul(column, 19349663) ^ Math.imul(which, 83492791);
  mixed = Math.imul(mixed ^ (mixed >>> 15), 0x2c1b3c6d);
  mixed = Math.imul(mixed ^ (mixed >>> 12), 0x297a2d39);
  return ((mixed ^ (mixed >>> 15)) >>> 0) / 2 ** 32;
}

/** How thick the woods are at a place, 0 to 1, and how steep: as `coverOf` in `ground/surface.ts`. */
export function woodsAt(
  { heightM, patchAt }: Growing,
  northM: number,
  eastM: number,
): { readonly woods: number; readonly steep: number } {
  const step = 5;
  const north = heightM(northM + step, eastM) - heightM(northM - step, eastM);
  const east = heightM(northM, eastM + step) - heightM(northM, eastM - step);
  const steep = Math.hypot(north, east) / (2 * step);
  const patch = (sizeM: number): number => patchAt(sizeM, northM, eastM);
  const hilly = smoothStep(0.1, 0.3, steep + patch(240) * 0.1);
  return { woods: hilly * smoothStep(-0.25, 0.15, patch(17) * 0.6 + patch(110)), steep };
}

/** What grows at a place, for a `share` of cells from 0 to 1. */
function kindAt(
  ground: Growing,
  northM: number,
  eastM: number,
  share: number,
): PlantKind | undefined {
  const { woods, steep } = woodsAt(ground, northM, eastM);
  if (steep > 0.8) {
    return undefined;
  }
  const trees = woods * TREES.woods + TREES.alone;
  if (share < trees) {
    return 'pine';
  }
  const patch = smoothStep(0.1, 0.4, ground.patchAt(60, northM, eastM));
  return share - trees < woods * SHRUBS.woods + patch * SHRUBS.patch ? 'shrub' : undefined;
}

/** Whether nothing of a `kind` may stand at a place, so that aircraft have room. */
function isKeptClear(kind: PlantKind, isPaved: boolean, northM: number, eastM: number): boolean {
  if (Math.hypot(northM, eastM) < CLEAR_M[kind]) {
    return true;
  }
  const { west, east, along } = APPROACH_M;
  const isApproach = Math.abs(northM) < along && eastM > -west && eastM < east;
  return isPaved && (besideM(northM, eastM) < BESIDE_M || (kind === 'pine' && isApproach));
}

/** The plant of a cell, if it has one. */
function plantIn(ground: Growing, row: number, column: number): Plant | undefined {
  const own = (which: number): number => chance(row, column, which);
  const northM = (row + 0.1 + 0.8 * own(0)) * CELL_M;
  const eastM = (column + 0.1 + 0.8 * own(1)) * CELL_M;
  const kind = kindAt(ground, northM, eastM, own(2));
  if (kind === undefined || isKeptClear(kind, ground.isPaved, northM, eastM)) {
    return undefined;
  }
  const [low, high] = HEIGHTS_M[kind];
  return {
    kind,
    northM,
    eastM,
    groundM: ground.heightM(northM, eastM),
    heightM: low + (high - low) * own(3) ** 1.5,
    turnRad: 2 * Math.PI * own(4),
  };
}

/** The plants of a square of cells: the `row`-th to the north and the `column`-th to the east. */
export function plantsIn(ground: Growing, row: number, column: number): readonly Plant[] {
  const line = Array.from({ length: SQUARE_CELLS }, (_, index) => index);
  return line.flatMap((up) =>
    line.flatMap((right) => {
      const plant = plantIn(ground, row * SQUARE_CELLS + up, column * SQUARE_CELLS + right);
      return plant === undefined ? [] : [plant];
    }),
  );
}
