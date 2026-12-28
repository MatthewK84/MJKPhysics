/**
 * The height of the ground that is drawn, at every place out to the horizon (#62).
 *
 * A scenario over uneven ground is drawn with the very heights that the engine has. One over flat ground
 * stays flat as far as it flies, and real hills rise beyond. Past the last heights the ground goes down
 * to a plain.
 */

/** Heights on a square grid, as the engine gives them (`crates/mjk-sim/src/drawing/scene.rs`). */
export interface Landscape {
  /** The first height's place: north and east of the start, in meters. */
  readonly southwest: readonly [north: number, east: number];
  /** From one height to the next, in meters. */
  readonly spacingM: number;
  /** Heights to the north and to the east. */
  readonly points: readonly [north: number, east: number];
  /** In meters above the start, in rows from the south, each from west to east. */
  readonly heightsM: Float32Array;
}

/** How much a slope through the start rises for each meter north, and for each meter east. */
export interface Rise {
  readonly north: number;
  readonly east: number;
}

/** The height of the ground at a place, in meters above the start. */
export type GroundHeight = (northM: number, eastM: number) => number;

/** From the start: the ground is as it is flown over up to the first, and as on the map from the second. */
interface Clearing {
  readonly endM: number;
  readonly hillsM: number;
}

const FLAT: Clearing = { endM: 1000, hillsM: 1600 };
/** A slope would be a mountain at 1 km. */
const SLOPE: Clearing = { endM: 100, hillsM: 600 };
/** A grid for a slope with nothing around it. */
const BARE = { spacingM: 10, points: 129 } as const;

/** From the last height to the plain, in meters. */
export const DOWN_TO_PLAIN_M = 6000;

/** 0 up to `from`, 1 from `to` on, and smooth between. As `smoothstep` on the graphics card. */
export function smoothStep(from: number, to: number, value: number): number {
  const share = Math.min(Math.max((value - from) / (to - from), 0), 1);
  return share * share * (3 - 2 * share);
}

function within(index: number, count: number): number {
  return Math.min(Math.max(index, 0), count - 1);
}

/** The ground as drawn. */
export class Land {
  readonly landscape: Landscape;
  /** The lowest and the highest place, in meters. The lowest is the plain's height. */
  readonly rangeM: readonly [lowest: number, highest: number];

  constructor(landscape: Landscape) {
    this.landscape = landscape;
    let [lowest, highest] = [Infinity, -Infinity];
    for (const heightM of landscape.heightsM) {
      lowest = Math.min(lowest, heightM);
      highest = Math.max(highest, heightM);
    }
    this.rangeM = [lowest, highest];
  }

  /**
   * The height of a point of the grid, which goes on beyond the heights there are. The graphics card
   * works it out in the same way (`mesh.ts`).
   */
  pointM(row: number, column: number): number {
    const { points, spacingM, heightsM } = this.landscape;
    const [north, east] = points;
    const [inRow, inColumn] = [within(row, north), within(column, east)];
    const heightM = heightsM[inRow * east + inColumn] ?? Number.NaN;
    const awayM = Math.hypot(row - inRow, column - inColumn) * spacingM;
    return heightM + (this.rangeM[0] - heightM) * smoothStep(0, DOWN_TO_PLAIN_M, awayM);
  }

  /** The height at a place, on the triangles that the engine's cells are made of. */
  readonly heightM: GroundHeight = (northM, eastM) => {
    const { southwest, spacingM } = this.landscape;
    const [up, right] = [(northM - southwest[0]) / spacingM, (eastM - southwest[1]) / spacingM];
    const [row, column] = [Math.floor(up), Math.floor(right)];
    const [north, east] = [up - row, right - column];
    const [corner, far] = [this.pointM(row, column), this.pointM(row + 1, column + 1)];
    // Both triangles have the southwest and the northeast corner.
    const side = north > east ? this.pointM(row + 1, column) : this.pointM(row, column + 1);
    return north > east
      ? corner + (side - corner) * north + (far - side) * east
      : corner + (side - corner) * east + (far - side) * north;
  };
}

/** The heights around a flight over a slope, which goes over into `around` in the distance. */
function cleared(around: Landscape, rise: Rise, { endM, hillsM }: Clearing): Landscape {
  const { points, spacingM, southwest } = around;
  const heightsM = around.heightsM.map((heightM, index) => {
    const northM = southwest[0] + Math.floor(index / points[1]) * spacingM;
    const eastM = southwest[1] + (index % points[1]) * spacingM;
    const slopeM = rise.north * northM + rise.east * eastM;
    const share = smoothStep(endM, hillsM, Math.hypot(northM, eastM));
    return slopeM + (heightM - slopeM) * share;
  });
  return { ...around, heightsM };
}

/** Level ground, of as many heights as a slope on it needs. */
function levelGround(isSlope: boolean): Landscape {
  const points = isSlope ? BARE.points : 2;
  const cornerM = (-BARE.spacingM * (points - 1)) / 2;
  return {
    southwest: [cornerM, cornerM],
    spacingM: BARE.spacingM,
    points: [points, points],
    heightsM: new Float32Array(points * points),
  };
}

/** The land of a flight over even ground that rises as `rise` says, with `hills` around it, if they are there. */
export function clearing(rise: Rise, hills?: Landscape): Land {
  const isSlope = rise.north !== 0 || rise.east !== 0;
  const around = hills ?? levelGround(isSlope);
  return new Land(cleared(around, rise, isSlope ? SLOPE : FLAT));
}
