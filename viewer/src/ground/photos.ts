/**
 * The photos of the ground's materials, as two textures with a layer for each material: one of colors, and
 * one of which way the surface faces (red and green) and how rough it is (blue).
 *
 * The page starts without them: a plain color stands in until they arrive, so the first picture does not
 * wait for 3 MB.
 */
import {
  DataArrayTexture,
  LinearFilter,
  LinearMipmapLinearFilter,
  NoColorSpace,
  RepeatWrapping,
  SRGBColorSpace,
} from 'three/webgpu';

import { LAYERS, MATERIALS } from './materials.ts';
import type { Layer } from './materials.ts';

/** The two textures of the ground. */
export interface GroundPhotos {
  readonly colors: DataArrayTexture;
  readonly details: DataArrayTexture;
}

/** Points along each side of a photo. */
const PHOTO_POINTS = 1024;
const CHANNELS = 4;

const FILES: Readonly<Record<Layer, { readonly color: URL; readonly detail: URL }>> = {
  grass: {
    color: new URL('./photos/grass-color.webp', import.meta.url),
    detail: new URL('./photos/grass-detail.jpg', import.meta.url),
  },
  soil: {
    color: new URL('./photos/soil-color.webp', import.meta.url),
    detail: new URL('./photos/soil-detail.jpg', import.meta.url),
  },
  concrete: {
    color: new URL('./photos/concrete-color.webp', import.meta.url),
    detail: new URL('./photos/concrete-detail.jpg', import.meta.url),
  },
  asphalt: {
    color: new URL('./photos/asphalt-color.webp', import.meta.url),
    detail: new URL('./photos/asphalt-detail.jpg', import.meta.url),
  },
  rock: {
    color: new URL('./photos/rock-color.webp', import.meta.url),
    detail: new URL('./photos/rock-detail.jpg', import.meta.url),
  },
};

/** A texture of square `layers`, `points` along each side. */
function layered(
  layers: readonly Uint8ClampedArray[],
  points: number,
  isColor: boolean,
): DataArrayTexture {
  const size = points * points * CHANNELS;
  const all = new Uint8Array(size * layers.length);
  layers.forEach((layer, index) => {
    all.set(layer, index * size);
  });
  const texture = new DataArrayTexture(all, points, points, layers.length);
  texture.colorSpace = isColor ? SRGBColorSpace : NoColorSpace;
  texture.wrapS = RepeatWrapping;
  texture.wrapT = RepeatWrapping;
  texture.magFilter = LinearFilter;
  texture.minFilter = LinearMipmapLinearFilter;
  texture.generateMipmaps = true;
  texture.needsUpdate = true;
  return texture;
}

/** A share of light as an sRGB picture stores it, from 0 to 255. */
function stored(light: number): number {
  const share = light <= 0.0031308 ? 12.92 * light : 1.055 * light ** (1 / 2.4) - 0.055;
  return 255 * share;
}

/** What stands in for the photos: each material's mean color, flat, and half way between its extremes. */
export function plainPhotos(): GroundPhotos {
  const colors = LAYERS.map((layer) => {
    const [red, green, blue] = MATERIALS[layer].mean;
    return new Uint8ClampedArray([stored(red), stored(green), stored(blue), 255]);
  });
  const details = LAYERS.map(() => new Uint8ClampedArray([128, 128, 128, 255]));
  return { colors: layered(colors, 1, true), details: layered(details, 1, false) };
}

/** The points of the picture at `url`, from its bottom row up. */
async function pointsOf(url: URL): Promise<Uint8ClampedArray> {
  const response = await fetch(url);
  if (!response.ok) {
    throw new Error(`${url.pathname} answered ${String(response.status)}`);
  }
  const picture = await createImageBitmap(await response.blob(), {
    colorSpaceConversion: 'none',
    imageOrientation: 'flipY',
  });
  const canvas = new OffscreenCanvas(PHOTO_POINTS, PHOTO_POINTS);
  const context = canvas.getContext('2d', { willReadFrequently: true });
  if (context === null) {
    throw new Error('the browser cannot read pictures');
  }
  context.drawImage(picture, 0, 0, PHOTO_POINTS, PHOTO_POINTS);
  picture.close();
  return context.getImageData(0, 0, PHOTO_POINTS, PHOTO_POINTS).data;
}

/** Loads the photos. Fails if one of them is not there or is not a picture. */
export async function loadPhotos(): Promise<GroundPhotos> {
  const [colors, details] = await Promise.all([
    Promise.all(LAYERS.map((layer) => pointsOf(FILES[layer].color))),
    Promise.all(LAYERS.map((layer) => pointsOf(FILES[layer].detail))),
  ]);
  return {
    colors: layered(colors, PHOTO_POINTS, true),
    details: layered(details, PHOTO_POINTS, false),
  };
}
