/** Where the points of the drawn ground are. The graphics card works them out in the same way (`mesh.ts`). */
import type { Land } from './land.ts';
import { movingFrom } from './levels.ts';
import type { Eye, LevelPlan, Patch } from './levels.ts';

/** A point of the ground: its place in the finest cells, and its height. */
export interface GroundPoint {
  readonly row: number;
  readonly column: number;
  readonly heightM: number;
}

/** `to` itself for a share of 1, or two points in one place would lie the last digit apart. */
function between(from: number, to: number, share: number): number {
  return share === 1 ? to : from + (to - from) * share;
}

/** How far the points of `level` that are `away` from the eye have moved onto the next level's. */
export function moved(plan: LevelPlan, level: number, away: number): number {
  if (level === plan.levels - 1) {
    return 0;
  }
  const [from, to] = movingFrom(plan, level);
  return Math.min(Math.max((away - from) / (to - from), 0), 1);
}

/** The point of `patch` that is `up` cells of its own to the north, and `right` to the east, of its corner. */
export function drawnPoint(
  land: Land,
  plan: LevelPlan,
  eye: Eye,
  patch: Patch,
  [up, right]: readonly [number, number],
): GroundPoint {
  const width = 2 ** patch.level;
  const [row, column] = [patch.row + up * width, patch.column + right * width];
  const nextRow = patch.row + 2 * Math.floor(up / 2) * width;
  const nextColumn = patch.column + 2 * Math.floor(right / 2) * width;
  const away = Math.hypot(row - eye.row, column - eye.column, eye.above);
  const share = moved(plan, patch.level, away);
  return {
    row: between(row, nextRow, share),
    column: between(column, nextColumn, share),
    heightM: between(land.pointM(row, column), land.pointM(nextRow, nextColumn), share),
  };
}
