/** The air's way through a rotor, as lines in the colors of its speed (#68). */
import { Matrix4, Vector3 } from 'three/webgpu';

import { toRenderPosition } from '../frames.ts';
import type { NedVector } from '../frames.ts';
import type { Lines } from './lines.ts';
import type { DiskLoads } from './loads.ts';
import type { Ramp } from './ramp.ts';
import {
  BEFORE,
  BEHIND,
  NUMBERS_EACH,
  PIECE,
  SECTORS_APART,
  STARTS,
  streamline,
} from './streamlines.ts';

/** The most pieces that the lines through a disk of `sectors` sectors have. */
export function mostPieces(sectors: number): number {
  const lines = (STARTS.length * sectors) / SECTORS_APART;
  return lines * Math.ceil((BEFORE + BEHIND) / PIECE);
}

/** From radii along the disk's axes to meters in those of the aircraft on the screen. */
function placing(disk: DiskLoads, hub: NedVector, up: NedVector): Matrix4 {
  const [trailing, advancing, down] = [disk.trailing, disk.advancing, up].map((own, column) => {
    const length = column === 2 ? -disk.tipM : disk.tipM;
    return new Vector3(...toRenderPosition(own)).multiplyScalar(length);
  });
  const matrix = new Matrix4();
  if (trailing !== undefined && advancing !== undefined && down !== undefined) {
    matrix.makeBasis(trailing, advancing, down);
  }
  return matrix.setPosition(new Vector3(...toRenderPosition(hub)));
}

/** The scale of the air's speed: its colors, and the speed of the last one. */
export interface SpeedScale {
  readonly ramp: Ramp;
  readonly speedMS: number;
}

/** Adds the pieces of `line`, whose points `matrix` places. */
function addLine(
  lines: Lines,
  line: readonly number[],
  matrix: Matrix4,
  { ramp, speedMS }: SpeedScale,
): void {
  let [from, to] = [new Vector3(), new Vector3()];
  let before = ramp.at(0);
  for (let start = 0; start < line.length; start += NUMBERS_EACH) {
    to.set(line[start] ?? 0, line[start + 1] ?? 0, line[start + 2] ?? 0).applyMatrix4(matrix);
    const color = ramp.at((line[start + 3] ?? 0) / speedMS);
    if (start > 0) {
      lines.add(from, to, before, color);
    }
    [from, to] = [to, from];
    before = color;
  }
}

/** Adds the lines through `disk`, of `sectors` sectors, at `hub` and pushing along `up`. */
export function drawFlow(
  lines: Lines,
  disk: DiskLoads,
  {
    hub,
    up,
    sectors,
  }: { readonly hub: NedVector; readonly up: NedVector; readonly sectors: number },
  scale: SpeedScale,
): void {
  const matrix = placing(disk, hub, up);
  for (const radius of STARTS) {
    for (let sector = 0; sector < sectors; sector += SECTORS_APART) {
      for (const half of streamline(disk, radius, sector, sectors)) {
        addLine(lines, half, matrix, scale);
      }
    }
  }
}
