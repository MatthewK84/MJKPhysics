/**
 * The way of the air through a rotor, from the engine's induced velocity in its disk (#68).
 *
 * The wake of an evenly loaded rotor is a tube of vortices. On its axis the air has half of its last
 * speed in the disk, and the rest follows with the distance: Eq. (FLOW-1). What a streamtube carries
 * stays the same, so it narrows as the air gets faster: Eq. (FLOW-2). The wind across the disk carries
 * all of it sideways.
 */
import type { DiskLoads } from './loads.ts';

/** A point of a streamline is four numbers: where it is, in radii of the rotor, from the hub toward
 * the trailing side, toward the advancing one, and down through the disk; and the speed of the air
 * there, m/s. */
export const NUMBERS_EACH = 4;

/** How far a line goes before and behind the disk, in radii, and the length of each piece. */
export const BEFORE = 1.8;
export const BEHIND = 3;
export const PIECE = 0.2;
/** Where the lines pass the disk, over the radius. */
export const STARTS = [0.9] as const;
/** There is one in every other sector. */
export const SECTORS_APART = 2;
/** A tube wider than this many times its width in the disk is not drawn: hardly any air moves there. */
const WIDEST = 2.5;
/** Of the speed in the disk; slower air has no way that can be followed. */
const LEAST = 0.02;

/** The length of the vector (`x`, `y`): `Math.hypot` takes several times as long. */
function length(x: number, y: number): number {
  return Math.sqrt(x * x + y * y);
}

/** The speed down along the axis at `down` radii below the disk: Eq. (FLOW-1). */
export function axialMS(axial: number, induced: number, down: number): number {
  return axial + induced * (1 + down / length(1, down));
}

/** The induced velocity where a line starts, m/s. */
function inducedAt(disk: DiskLoads, radius: number, sector: number, sectors: number): number {
  const rings = disk.inducedMS.length / sectors;
  const share = (radius * disk.tipM - disk.rootM) / (disk.tipM - disk.rootM);
  const ring = Math.min(Math.max(Math.floor(share * rings), 0), rings - 1);
  return disk.inducedMS[ring * sectors + sector] ?? Number.NaN;
}

/** Where a line passes the disk, and the induced velocity there. */
interface Start {
  readonly trailing: number;
  readonly advancing: number;
  readonly induced: number;
}

/** Appends one line from the disk on to `line`, `way` 1 with the air or -1 against it. */
function trace(line: number[], disk: DiskLoads, start: Start, way: 1 | -1): void {
  const { axialMS: axial, edgewiseMS: edgewise } = disk;
  const { trailing, advancing, induced } = start;
  const inDisk = axial + induced;
  const pieces = Math.round((way === 1 ? BEHIND : BEFORE) / PIECE);
  let [aside, down] = [0, 0];
  let through = inDisk;
  for (let piece = 0; piece < pieces; piece += 1) {
    const step = (way * PIECE) / length(through, edgewise);
    aside += step * edgewise;
    down += step * through;
    through = axialMS(axial, induced, down);
    const narrowed = Math.sqrt(inDisk / through);
    if (!(through / inDisk > LEAST) || narrowed > WIDEST) {
      break;
    }
    line.push(trailing * narrowed + aside, advancing * narrowed, down, length(through, edgewise));
  }
}

/**
 * The line that passes the disk at `radius` of its tip's and in `sector` of `sectors`: the points from
 * the disk on against the air, and those with it, both with the one in the disk first. Empty where the
 * air turns back within reach of the rotor, as in a descent into its own wake: there the model has no
 * answer.
 */
export function streamline(
  disk: DiskLoads,
  radius: number,
  sector: number,
  sectors: number,
): readonly (readonly number[])[] {
  const induced = inducedAt(disk, radius, sector, sectors);
  const inDisk = disk.axialMS + induced;
  const last = axialMS(disk.axialMS, induced, BEHIND);
  if (!(inDisk * last > 0) || !(Math.abs(inDisk) > 0)) {
    return [];
  }
  const angle = (2 * Math.PI * sector) / sectors;
  const start = {
    trailing: radius * Math.cos(angle),
    advancing: radius * Math.sin(angle),
    induced,
  };
  return ([-1, 1] as const).map((way) => {
    const line = [start.trailing, start.advancing, 0, length(inDisk, disk.edgewiseMS)];
    trace(line, disk, start, way);
    return line;
  });
}
