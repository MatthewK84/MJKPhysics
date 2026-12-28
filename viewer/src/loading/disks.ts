/** Each rotor's disk, every sector in the color of the thrust that it carries (#68). */
import {
  BufferAttribute,
  BufferGeometry,
  DoubleSide,
  DynamicDrawUsage,
  Group,
  Matrix4,
  Mesh,
  MeshBasicNodeMaterial,
  Vector3,
} from 'three/webgpu';
import { attribute, vec4 } from 'three/tsl';

import { toRenderPosition } from '../frames.ts';
import type { NedVector } from '../frames.ts';
import type { DiskLoads, LoadingShape } from './loads.ts';
import type { Ramp } from './ramp.ts';

/** Straight pieces of each sector's edges, so that the disk looks round. */
const PIECES = 2;
const CORNERS = 4;
/** So much of the disk hides what is behind it. */
const OPACITY = 0.8;
/** The disk is drawn this part of its radius above the blades, which would cut through it. */
const ABOVE = 0.06;

/** Where the corners of each piece are, in a disk whose tips are 1 from the hub and its root `root`. */
function corners({ rings, sectors }: LoadingShape, root: number): Float32Array {
  const places: number[] = [];
  const width = (1 - root) / rings;
  const turn = (2 * Math.PI) / sectors;
  for (let piece = 0; piece < rings * sectors * PIECES; piece += 1) {
    const ring = Math.floor(piece / (sectors * PIECES));
    const along = piece % (sectors * PIECES);
    const [inner, outer] = [root + ring * width, root + (ring + 1) * width];
    // Sector 0 has its middle at the angle 0.
    const [first, last] = [along, along + 1].map((edge) => (edge / PIECES - 0.5) * turn);
    for (const [radius, angle = 0] of [
      [inner, first],
      [outer, first],
      [outer, last],
      [inner, last],
    ] as const) {
      places.push(radius * Math.cos(angle), radius * Math.sin(angle), 0);
    }
  }
  return new Float32Array(places);
}

function shapeOf(loading: LoadingShape, root: number): BufferGeometry {
  const shape = new BufferGeometry();
  const places = corners(loading, root);
  shape.setAttribute('position', new BufferAttribute(places, 3));
  const colors = new BufferAttribute(new Float32Array(places.length), 3);
  shape.setAttribute('light', colors.setUsage(DynamicDrawUsage));
  const pieces = places.length / 3 / CORNERS;
  const index = Array.from({ length: pieces }, (_, piece) =>
    [0, 1, 2, 0, 2, 3].map((corner) => piece * CORNERS + corner),
  );
  shape.setIndex(index.flat());
  return shape;
}

function materialOf(): MeshBasicNodeMaterial {
  const material = new MeshBasicNodeMaterial({ side: DoubleSide, depthWrite: false });
  material.transparent = true;
  material.fog = false;
  material.outputNode = vec4(attribute<'vec3'>('light', 'vec3'), OPACITY);
  return material;
}

/** One rotor. */
class Disk {
  readonly mesh = new Mesh<BufferGeometry, MeshBasicNodeMaterial>(undefined, materialOf());
  readonly #loading: LoadingShape;
  #root = Number.NaN;

  constructor(loading: LoadingShape) {
    this.#loading = loading;
    this.mesh.matrixAutoUpdate = false;
    this.mesh.frustumCulled = false;
    this.mesh.renderOrder = -1;
  }

  hide(): void {
    this.mesh.visible = false;
  }

  show(disk: DiskLoads, hub: NedVector, ramp: Ramp, mostPa: number): void {
    this.mesh.visible = true;
    const root = disk.rootM / disk.tipM;
    if (root !== this.#root) {
      this.#root = root;
      this.mesh.geometry.dispose();
      this.mesh.geometry = shapeOf(this.#loading, root);
    }
    this.#place(disk, hub);
    const light = this.mesh.geometry.getAttribute('light');
    const each = PIECES * CORNERS * light.itemSize;
    disk.pressurePa.forEach((pressure, sector) => {
      const color = ramp.at(pressure / mostPa);
      for (let corner = sector * each; corner < (sector + 1) * each; corner += light.itemSize) {
        color.toArray(light.array, corner);
      }
    });
    light.needsUpdate = true;
  }

  #place({ trailing, advancing, tipM }: DiskLoads, hub: NedVector): void {
    const [x, y] = [trailing, advancing].map((own) => new Vector3(...toRenderPosition(own)));
    if (x === undefined || y === undefined) {
      return;
    }
    // Up in body axes, whichever way the rotor turns.
    const up = new Vector3().crossVectors(x, y);
    up.multiplyScalar(Math.sign(up.y) || 1);
    const middle = new Vector3(...toRenderPosition(hub)).addScaledVector(up, ABOVE * tipM);
    this.mesh.matrix = new Matrix4()
      .makeBasis(x, y, up)
      .scale(new Vector3(tipM, tipM, tipM))
      .setPosition(middle);
    this.mesh.matrixWorldNeedsUpdate = true;
  }
}

/** The disks of an aircraft whose rotors have these `hubs`. */
export class Disks {
  readonly group = new Group();
  readonly #disks: readonly Disk[];
  readonly #hubs: readonly NedVector[];

  constructor(loading: LoadingShape, hubs: readonly NedVector[]) {
    this.#hubs = hubs;
    this.#disks = hubs.map(() => new Disk(loading));
    this.group.add(...this.#disks.map(({ mesh }) => mesh));
  }

  /** Colors them by `rotors`, with the last color at `mostPa`. A rotor that stands has no disk. */
  show(rotors: readonly (DiskLoads | undefined)[], ramp: Ramp, mostPa: number): void {
    this.#disks.forEach((disk, index) => {
      const [loads, hub] = [rotors[index], this.#hubs[index]];
      if (loads === undefined || hub === undefined || loads.pressurePa.every((own) => own === 0)) {
        disk.hide();
      } else {
        disk.show(loads, hub, ramp, mostPa);
      }
    });
  }

  dispose(): void {
    for (const { mesh } of this.#disks) {
      mesh.geometry.dispose();
      mesh.material.dispose();
    }
  }
}
