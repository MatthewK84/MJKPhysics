/**
 * Which squares of ground are drawn, and how finely: fine near the camera, coarse far away (#62).
 *
 * The ground is cut into squares of the same number of cells. A square of the next level is twice as wide,
 * and so are its cells. Toward the end of a level its points move until they lie on the next level's
 * triangles, so two levels meet without a gap. This is F. Strugar's "Continuous Distance-Dependent Level
 * of Detail" (2009).
 *
 * Lengths here are in cells of the finest level. Distances are over the map, with the camera's height
 * above the ground: the same everywhere, so two squares agree on the points they share.
 */

/** How the levels follow one another. */
export interface LevelPlan {
  /** Cells along each side of a square, a power of 2. */
  readonly side: number;
  /** Where the finest level ends. Each level after it reaches twice as far. */
  readonly reach: number;
  readonly levels: number;
}

/** A square of ground. */
export interface Patch {
  /** The southwest corner. */
  readonly row: number;
  readonly column: number;
  readonly level: number;
}

/** Where the ground is seen from. */
export interface Eye {
  readonly row: number;
  readonly column: number;
  /** Above the ground below it. */
  readonly above: number;
}

/** The part of a level's reach from which its points move onto the next level's triangles. */
export const MOVES_FROM = 0.8;
/** The ground reaches this many finest cells from its middle to each side. */
export const HALF = 4096;

/** The plan for squares of `side` cells whose finest level reaches `reach` cells. */
export function planOf(side: number, reach: number): LevelPlan {
  return { side, reach, levels: Math.log2((2 * HALF) / side) + 1 };
}

/** Where the points of `level` begin to move and where they have arrived. */
export function movingFrom({ reach }: LevelPlan, level: number): readonly [number, number] {
  const end = reach * 2 ** level;
  return [end * MOVES_FROM, end];
}

/** From the eye to the nearest point of a square `width` wide. */
function nearest({ row, column, above }: Eye, patch: Patch, width: number): number {
  const past = (at: number, from: number): number => Math.max(from - at, at - from - width, 0);
  return Math.hypot(past(row, patch.row), past(column, patch.column), above);
}

/** The four squares that `patch` is made of. */
function quarters({ row, column, level }: Patch, width: number): readonly Patch[] {
  const half = width / 2;
  return [0, half].flatMap((up) =>
    [0, half].map((right) => ({ row: row + up, column: column + right, level: level - 1 })),
  );
}

/**
 * The squares to draw for `eye`, on ground whose southwest corner is `corner`. A square that `isSeen`
 * says no to is left out, with all that is in it.
 */
export function patchesFor(
  plan: LevelPlan,
  corner: readonly [row: number, column: number],
  eye: Eye,
  isSeen: (patch: Patch, width: number) => boolean,
): readonly Patch[] {
  return split(plan, [{ row: corner[0], column: corner[1], level: plan.levels - 1 }], eye, isSeen);
}

/** The squares of the last level that lie within its reach of `eye`, wherever that is. */
export function lastLevelAround(plan: LevelPlan, eye: Eye): readonly Patch[] {
  const level = plan.levels - 1;
  const [width, reach] = [plan.side * 2 ** level, plan.reach * 2 ** level];
  const along = (at: number): readonly number[] => {
    const first = Math.floor((at - reach) / width);
    const count = Math.floor((at + reach) / width) - first + 1;
    return Array.from({ length: count }, (_, index) => (first + index) * width);
  };
  const columns = along(eye.column);
  const all = along(eye.row).flatMap((row) => columns.map((column) => ({ row, column, level })));
  return all.filter((patch) => nearest(eye, patch, width) < reach);
}

/** `from`, squares of the last level, and in their place finer ones where `eye` is near. */
export function split(
  plan: LevelPlan,
  from: readonly Patch[],
  eye: Eye,
  isSeen: (patch: Patch, width: number) => boolean,
): readonly Patch[] {
  const chosen: Patch[] = [];
  let open = from;
  for (let level = plan.levels - 1; level >= 0; level -= 1) {
    const width = plan.side * 2 ** level;
    const finer = plan.reach * 2 ** (level - 1);
    const seen = open.filter((patch) => isSeen(patch, width));
    const isSplit = (patch: Patch): boolean => level > 0 && nearest(eye, patch, width) < finer;
    chosen.push(...seen.filter((patch) => !isSplit(patch)));
    open = seen.filter(isSplit).flatMap((patch) => quarters(patch, width));
  }
  return chosen;
}
