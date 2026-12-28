/**
 * Uneven patches, read from one small picture of them. Working them out for each point of the screen
 * would take most of the time the ground takes.
 */
import {
  DataTexture,
  LinearFilter,
  LinearMipmapLinearFilter,
  RedFormat,
  RepeatWrapping,
} from 'three/webgpu';

import { mulberry32 } from './random.ts';

/** How many patches lie along each side of the picture before it repeats. */
export const PATCHES = 64;
/** Points along each patch. */
const PATCH_POINTS = 8;
/** The standard deviation of the patches: that of the noise that shaders usually work out. */
const SPREAD = 0.25;

/** From 0 to 1 without a kink at either end. */
function eased(share: number): number {
  return share ** 3 * (share * (share * 6 - 15) + 10);
}

/** The slope of the noise at each corner of the patches, as an angle. */
function slopes(): Float64Array {
  const random = mulberry32(62);
  return Float64Array.from({ length: PATCHES * PATCHES }, () => 2 * Math.PI * random());
}

/** Perlin's noise at a place in patches; it repeats after `PATCHES` of them. */
function noiseAt(angles: Float64Array, x: number, y: number): number {
  const [column, row] = [Math.floor(x), Math.floor(y)];
  const corner = (right: number, up: number): number => {
    const index = ((row + up) % PATCHES) * PATCHES + ((column + right) % PATCHES);
    const angle = angles[index] ?? 0;
    return Math.cos(angle) * (x - column - right) + Math.sin(angle) * (y - row - up);
  };
  const [across, along] = [eased(x - column), eased(y - row)];
  const low = corner(0, 0) + (corner(1, 0) - corner(0, 0)) * across;
  const high = corner(0, 1) + (corner(1, 1) - corner(0, 1)) * across;
  return low + (high - low) * along;
}

/** The patches at the points of the picture, row after row: 0 on average, and hardly ever beyond ±1. */
export function patchPoints(): Float64Array {
  const points = PATCHES * PATCH_POINTS;
  const angles = slopes();
  const values = Float64Array.from({ length: points * points }, (_, index) =>
    noiseAt(
      angles,
      ((index % points) + 0.5) / PATCH_POINTS,
      (Math.floor(index / points) + 0.5) / PATCH_POINTS,
    ),
  );
  const mean = values.reduce((sum, value) => sum + value, 0) / values.length;
  const square = values.reduce((sum, value) => sum + (value - mean) ** 2, 0) / values.length;
  return values.map((value) => ((value - mean) * SPREAD) / Math.sqrt(square));
}

/** The patches in 256 steps, row after row: -1 is 0 and 1 is 255. */
function patchSteps(): Uint8Array<ArrayBuffer> {
  return Uint8Array.from(patchPoints(), (value) =>
    Math.round(255 * Math.min(Math.max(0.5 + value / 2, 0), 1)),
  );
}

/** Patches of about `sizeM` at a place: what `unevenAt` reads from the picture on the graphics card. */
export type PatchReader = (sizeM: number, northM: number, eastM: number) => number;

/** Where the picture of patches of a size begins, in pictures, so that no place has the middle of them all. */
export function beginning(sizeM: number): number {
  return sizeM * 7.31;
}

/** Reads the patches without a graphics card. */
export function patchReader(): PatchReader {
  const points = PATCHES * PATCH_POINTS;
  const steps = patchSteps();
  const at = (column: number, row: number): number =>
    steps[(row & (points - 1)) * points + (column & (points - 1))] ?? 0;
  return (sizeM, northM, eastM) => {
    const along = (placeM: number): number =>
      (placeM / (sizeM * PATCHES) + beginning(sizeM)) * points - 0.5;
    const [x, y] = [along(eastM), along(northM)];
    const [column, row] = [Math.floor(x), Math.floor(y)];
    const [right, up] = [x - column, y - row];
    const low = at(column, row) * (1 - right) + at(column + 1, row) * right;
    const high = at(column, row + 1) * (1 - right) + at(column + 1, row + 1) * right;
    return ((low + (high - low) * up) / 255) * 2 - 1;
  };
}

/** The picture of the patches: -1 is black and 1 is white. */
export function patchPicture(): DataTexture {
  const points = PATCHES * PATCH_POINTS;
  const shares = patchSteps();
  const texture = new DataTexture(shares, points, points, RedFormat);
  texture.wrapS = RepeatWrapping;
  texture.wrapT = RepeatWrapping;
  texture.magFilter = LinearFilter;
  texture.minFilter = LinearMipmapLinearFilter;
  texture.generateMipmaps = true;
  texture.needsUpdate = true;
  return texture;
}
