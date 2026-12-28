/**
 * The ground: grass worn down to soil in places, with rock and woods on the hills. A flight over flat ground
 * starts on a concrete apron with a helipad, 40 m west of a runway. What the ground is made of depends on the
 * place alone, so no two surfaces compete for the same height.
 *
 * The apron's joints are 1 m apart, along north and east through the start, to judge distances by.
 */
import { transformNormalToView, uniform, vec2 } from 'three/tsl';
import { Mesh, MeshStandardNodeMaterial } from 'three/webgpu';
import type { Node, PerspectiveCamera } from 'three/webgpu';

import { clearing } from '../terrain/land.ts';
import type { Land } from '../terrain/land.ts';
import { TerrainMesh } from '../terrain/mesh.ts';
import type { TerrainQuality } from '../terrain/mesh.ts';
import { east, north } from './marks.ts';
import { loadPhotos, plainPhotos } from './photos.ts';
import { photoNodes } from './sampling.ts';
import type { PhotoNodes } from './sampling.ts';
import { facing, groundSurface } from './surface.ts';
import type { GroundColors, GroundLay } from './surface.ts';

/** How much work goes into the ground. */
export interface GroundQuality {
  /** Whether the photos' repeats are hidden, for twice the work. */
  readonly isVaried: boolean;
  /** Samples along a photo that is seen at a slant. */
  readonly slantSamples: number;
  readonly terrain: TerrainQuality;
}

const LEVEL = { north: 0, east: 0 } as const;

/** The ground, plain until its photos are loaded, and flat until its land is known. */
export class Ground {
  readonly mesh: Mesh;
  readonly #terrain: TerrainMesh;
  readonly #photos: PhotoNodes;
  readonly #slantSamples: number;
  readonly #paving = uniform(1);
  #land = clearing(LEVEL);

  constructor(colors: GroundColors, { isVaried, slantSamples, terrain }: GroundQuality) {
    this.#slantSamples = slantSamples;
    this.#photos = photoNodes(plainPhotos());
    this.#terrain = new TerrainMesh(this.#land, terrain);
    const lay = { rise: this.#terrain.rise, paving: this.#paving, place: vec2(east, north) };
    const surface = groundSurface(colors, this.#photos, isVaried, lay);
    const material = new MeshStandardNodeMaterial();
    material.positionNode = this.#terrain.position;
    material.colorNode = surface.color;
    material.roughnessNode = surface.roughness;
    material.normalNode = transformNormalToView(facing(surface.slope));
    this.mesh = new Mesh(this.#terrain.geometry, material);
    this.mesh.receiveShadow = true;
    // The squares out of sight are left out one by one.
    this.mesh.frustumCulled = false;
  }

  /** The pictures that the ground is drawn from. */
  get photos(): PhotoNodes {
    return this.#photos;
  }

  /** The lay of the land at a `place`, east and north of the start, for what grows there. */
  layAt(place: Node<'vec2'>): GroundLay {
    return { rise: this.#terrain.riseAt(place), paving: this.#paving, place };
  }

  /** The height of the ground there. */
  heightAt(place: Node<'vec2'>): Node<'float'> {
    return this.#terrain.heightAt(place);
  }

  /** The land that is drawn. */
  get land(): Land {
    return this.#land;
  }

  /** Whether it has an apron and a runway. */
  get isPaved(): boolean {
    return this.#paving.value === 1;
  }

  /** Draws `land` from now on, with an apron and a runway if it `isPaved`. */
  show(land: Land, isPaved: boolean): void {
    this.#land = land;
    this.#terrain.show(land);
    this.#paving.value = isPaved ? 1 : 0;
  }

  /** Gets the ground ready for a picture from `camera`. */
  look(camera: PerspectiveCamera): void {
    this.#terrain.look(camera);
  }

  /** Loads the photos and draws with them from then on. Fails if they can't be loaded. */
  async detail(): Promise<void> {
    const { colors, details } = await loadPhotos();
    for (const picture of [colors, details]) {
      picture.anisotropy = this.#slantSamples;
    }
    this.#photos.colors.value = colors;
    this.#photos.details.value = details;
  }
}
