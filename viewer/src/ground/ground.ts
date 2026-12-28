/**
 * The ground: grass worn down to soil in places, a concrete apron with a helipad at the start, and a
 * runway 40 m to the east. One flat surface at height 0 whose material depends on the place, so no two
 * surfaces compete for the same height.
 *
 * The apron's joints are 1 m apart, along north and east through the start, to judge distances by.
 */
import { transformNormalToView } from 'three/tsl';
import { Mesh, MeshStandardNodeMaterial, PlaneGeometry } from 'three/webgpu';

import { loadPhotos, plainPhotos } from './photos.ts';
import { photoNodes } from './sampling.ts';
import { facing, groundSurface } from './surface.ts';
import type { GroundColors } from './surface.ts';

/** From the start to the ground's edge, in meters: beyond the horizon for a camera this low. */
const REACH_M = 4000;
/**
 * The ground is made of squares of this size, in meters. In a single one, a graphics driver has
 * too few digits for the places near the camera, and the pattern slides by up to 0.2 m.
 */
const SQUARE_M = 100;

/** How much work goes into the ground. */
export interface GroundQuality {
  /** Whether the photos' repeats are hidden, for twice the work. */
  readonly isVaried: boolean;
  /** Samples along a photo that is seen at a slant. */
  readonly slantSamples: number;
}

/** The ground, plain until its photos are loaded. */
export interface Ground {
  readonly mesh: Mesh;
  /** Loads the photos and draws with them from then on. Fails if they can't be loaded. */
  readonly detail: () => Promise<void>;
}

/** Builds the ground. */
export function buildGround(
  colors: GroundColors,
  { isVaried, slantSamples }: GroundQuality,
): Ground {
  const photos = photoNodes(plainPhotos());
  const surface = groundSurface(colors, photos, isVaried);
  const material = new MeshStandardNodeMaterial();
  material.colorNode = surface.color;
  material.roughnessNode = surface.roughness;
  material.normalNode = transformNormalToView(facing(surface.slope));
  const [size, squares] = [2 * REACH_M, (2 * REACH_M) / SQUARE_M];
  const mesh = new Mesh(new PlaneGeometry(size, size, squares, squares), material);
  mesh.rotation.x = -Math.PI / 2;
  mesh.receiveShadow = true;
  const detail = async (): Promise<void> => {
    const loaded = await loadPhotos();
    for (const texture of [loaded.colors, loaded.details]) {
      texture.anisotropy = slantSamples;
    }
    photos.colors.value = loaded.colors;
    photos.details.value = loaded.details;
  };
  return { mesh, detail };
}
