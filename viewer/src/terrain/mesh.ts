/** The ground's shape on the graphics card: one square of triangles, drawn many times (#62). */
import {
  Fn,
  attribute,
  clamp,
  float,
  floor,
  fract,
  ivec2,
  length,
  max,
  min,
  mix,
  positionGeometry,
  positionPrevious,
  positionWorld,
  select,
  smoothstep,
  texture,
  textureLoad,
  uniform,
  vec2,
  vec3,
} from 'three/tsl';
import {
  Box3,
  ClampToEdgeWrapping,
  DataTexture,
  DataUtils,
  Float32BufferAttribute,
  FloatType,
  Frustum,
  HalfFloatType,
  InstancedBufferAttribute,
  InstancedBufferGeometry,
  LinearFilter,
  LinearMipmapLinearFilter,
  Matrix4,
  RGFormat,
  RedFormat,
  Vector2,
  Vector3,
} from 'three/webgpu';
import type { Node, PerspectiveCamera } from 'three/webgpu';

import { DOWN_TO_PLAIN_M } from './land.ts';
import type { Land } from './land.ts';
import { HALF, movingFrom, patchesFor, planOf } from './levels.ts';
import type { Eye, LevelPlan, Patch } from './levels.ts';

type Float = Node<'float'>;
type Vec2 = Node<'vec2'>;
type Vec3 = Node<'vec3'>;

/** How finely the ground's shape is drawn. */
export interface TerrainQuality {
  /** Cells along each side of a square. */
  readonly side: number;
  /** How far every height is drawn, in cells. */
  readonly reach: number;
}

/** The most squares in one picture: a fisheye lens at the finest level sees about 1500. */
export const MOST = 4096;
/** What a square needs to be told: its southwest corner, its cells' width and whether its points move. */
const NUMBERS = 4;

/** One square: its points count its cells, to the east and to the north. */
export function squareGeometry(side: number): InstancedBufferGeometry {
  const line = Array.from({ length: side + 1 }, (_, index) => index);
  const points = line.flatMap((row) => line.flatMap((column) => [column, 0, row]));
  const cells = line.slice(1).flatMap((row) => line.slice(1).map((column) => [row, column]));
  const at = (row: number, column: number): number => row * (side + 1) + column;
  const triangles = cells.flatMap(([row = 0, column = 0]) => {
    const [southwest, northeast] = [at(row - 1, column - 1), at(row, column)];
    const [southeast, northwest] = [at(row - 1, column), at(row, column - 1)];
    // Cut from southwest to northeast, as the engine cuts them.
    return [southwest, southeast, northeast, southwest, northeast, northwest];
  });
  const geometry = new InstancedBufferGeometry();
  geometry.setAttribute('position', new Float32BufferAttribute(points, 3));
  geometry.setIndex(triangles);
  return geometry;
}

/** The heights as a picture with one number for each point. */
function heightPicture({ landscape: { heightsM, points } }: Land): DataTexture {
  const [north, east] = points;
  const picture = new DataTexture(new Float32Array(heightsM), east, north, RedFormat, FloatType);
  picture.needsUpdate = true;
  return picture;
}

/** How steeply the ground rises to the east and to the north at each point, from the points beside it. */
function risePicture(land: Land): DataTexture {
  const { points, spacingM } = land.landscape;
  const [north, east] = points;
  const rises = new Uint16Array(2 * north * east);
  for (let index = 0; index < north * east; index += 1) {
    const [row, column] = [Math.floor(index / east), index % east];
    const toEast = land.pointM(row, column + 1) - land.pointM(row, column - 1);
    const toNorth = land.pointM(row + 1, column) - land.pointM(row - 1, column);
    rises[2 * index] = DataUtils.toHalfFloat(toEast / (2 * spacingM));
    rises[2 * index + 1] = DataUtils.toHalfFloat(toNorth / (2 * spacingM));
  }
  const picture = new DataTexture(rises, east, north, RGFormat, HalfFloatType);
  picture.wrapS = ClampToEdgeWrapping;
  picture.wrapT = ClampToEdgeWrapping;
  picture.magFilter = LinearFilter;
  picture.minFilter = LinearMipmapLinearFilter;
  picture.generateMipmaps = true;
  picture.needsUpdate = true;
  return picture;
}

/** The ground's shape: which squares there are, where their points are, and which way it faces. */
export class TerrainMesh {
  readonly geometry: InstancedBufferGeometry;
  /** Where each point is, on the screen's axes. */
  readonly position: Vec3;
  /** How steeply the ground rises to the east and to the north. */
  readonly rise: Vec2;
  readonly #plan: LevelPlan;
  readonly #squares: InstancedBufferAttribute;
  readonly #heights;
  readonly #rises;
  /** North and east of the start, as `#eye`: the second number is the one to the north. */
  readonly #southwest = uniform(new Vector2());
  readonly #points = uniform(new Vector2());
  readonly #spacing = uniform(1);
  readonly #plain = uniform(0);
  readonly #eye = uniform(new Vector3());
  #land: Land;

  constructor(land: Land, { side, reach }: TerrainQuality) {
    this.#plan = planOf(side, reach);
    this.geometry = squareGeometry(side);
    this.#squares = new InstancedBufferAttribute(new Float32Array(MOST * NUMBERS), NUMBERS);
    this.geometry.setAttribute('square', this.#squares);
    this.geometry.instanceCount = 0;
    this.#land = land;
    this.#heights = texture(heightPicture(land));
    this.#rises = texture(risePicture(land));
    this.position = this.#positionNode();
    this.rise = this.#riseNode();
    this.#measure(land);
  }

  /** Draws `land` from now on. */
  show(land: Land): void {
    this.#land = land;
    this.#heights.value.dispose();
    this.#rises.value.dispose();
    this.#heights.value = heightPicture(land);
    this.#rises.value = risePicture(land);
    this.#measure(land);
  }

  /** Chooses the squares that `camera` sees, which has to be done before each picture. */
  look(camera: PerspectiveCamera): void {
    camera.updateMatrixWorld();
    const { southwest, spacingM, points } = this.#land.landscape;
    const { x, y, z } = camera.position;
    const above = Math.abs(y - this.#land.heightM(-z, x)) / spacingM;
    const eye: Eye = {
      row: (-z - southwest[0]) / spacingM,
      column: (x - southwest[1]) / spacingM,
      above,
    };
    this.#eye.value.set(eye.column, eye.row, above);
    const seen = new Frustum().setFromProjectionMatrix(
      new Matrix4().multiplyMatrices(camera.projectionMatrix, camera.matrixWorldInverse),
      camera.coordinateSystem,
      camera.reversedDepth,
    );
    const corner = [Math.floor(points[0] / 2) - HALF, Math.floor(points[1] / 2) - HALF] as const;
    const isSeen = (patch: Patch, width: number): boolean =>
      seen.intersectsBox(this.#box(patch, width));
    this.#fill(patchesFor(this.#plan, corner, eye, isSeen));
  }

  /** The height of the ground at a place, east and north of the start. As `Land.heightM`. */
  heightAt(place: Vec2): Float {
    const cell = place.sub(this.#southwest).div(this.#spacing);
    const corner = floor(cell).toVar();
    const { x: east, y: north } = fract(cell);
    const isNorthern = north.greaterThan(east);
    const low = this.#height(corner);
    const side = this.#height(corner.add(select(isNorthern, vec2(0, 1), vec2(1, 0))));
    const high = this.#height(corner.add(1));
    const [first, second] = [max(north, east), min(north, east)];
    return low.add(side.sub(low).mul(first)).add(high.sub(side).mul(second));
  }

  /** How steeply the ground rises there. */
  riseAt(place: Vec2): Vec2 {
    const cell = place.sub(this.#southwest).div(this.#spacing);
    const rise = this.#rises.sample(cell.add(0.5).div(this.#points)).level(float(0)).xy;
    return rise.mul(this.#beyond(cell).oneMinus());
  }

  /** The number of triangles in the picture. */
  get triangles(): number {
    return 2 * this.#plan.side ** 2 * this.geometry.instanceCount;
  }

  /** A box around a square, as high as the highest ground there is. */
  #box({ row, column }: Patch, width: number): Box3 {
    const { southwest, spacingM } = this.#land.landscape;
    const [lowest, highest] = this.#land.rangeM;
    const [southM, westM] = [southwest[0] + row * spacingM, southwest[1] + column * spacingM];
    const wideM = width * spacingM;
    return new Box3(
      new Vector3(westM, lowest, -southM - wideM),
      new Vector3(westM + wideM, highest, -southM),
    );
  }

  #fill(patches: readonly Patch[]): void {
    const shown = patches.slice(0, MOST);
    const last = this.#plan.levels - 1;
    shown.forEach(({ row, column, level }, index) => {
      this.#squares.setXYZW(index, column, row, 2 ** level, level === last ? 0 : 1);
    });
    this.#squares.needsUpdate = true;
    this.geometry.instanceCount = shown.length;
  }

  #measure({ landscape: { southwest, points, spacingM }, rangeM }: Land): void {
    this.#southwest.value.set(southwest[1], southwest[0]);
    this.#points.value.set(points[1], points[0]);
    this.#spacing.value = spacingM;
    this.#plain.value = rangeM[0];
  }

  /** How far a point lies beyond the heights there are: 0 among them, 1 on the plain. */
  #beyond(cell: Vec2): Float {
    const inside = clamp(cell, vec2(0, 0), this.#points.sub(1));
    const awayM = length(cell.sub(inside)).mul(this.#spacing);
    return smoothstep(0, DOWN_TO_PLAIN_M, awayM);
  }

  /** The height of a point of the grid. As `Land.pointM`. */
  #height(cell: Vec2): Float {
    const inside = clamp(cell, vec2(0, 0), this.#points.sub(1));
    const heightM = textureLoad(this.#heights, ivec2(inside)).x;
    return mix(heightM, this.#plain, this.#beyond(cell));
  }

  #positionNode(): Vec3 {
    const placed = Fn((): Vec3 => {
      const square = attribute<'vec4'>('square', 'vec4');
      const inSquare = positionGeometry.xz;
      const cell = square.xy.add(inSquare.mul(square.z)).toVar();
      // The points of the next level's squares: every other one.
      const coarse = square.xy.add(floor(inSquare.mul(0.5)).mul(square.z.mul(2))).toVar();
      const away = length(vec3(cell.sub(this.#eye.xy), this.#eye.z));
      const [from, to] = movingFrom(this.#plan, 0);
      const way = clamp(
        away
          .div(square.z)
          .sub(from)
          .div(to - from),
        0,
        1,
      ).mul(square.w);
      const own = vec3(cell, this.#height(cell));
      const next = vec3(coarse, this.#height(coarse)).toVar();
      // Points that have arrived are exactly there, or gaps as wide as the last digit would sparkle.
      const at = select(way.equal(1), next, mix(own, next, way)).toVar();
      const ground = at.xy.mul(this.#spacing).add(this.#southwest);
      const place = vec3(ground.x, at.z, ground.y.negate()).toVar();
      // Where the point was in the picture before, for what smooths edges over time.
      positionPrevious.assign(place);
      return place;
    });
    return placed();
  }

  #riseNode(): Vec2 {
    const place = vec2(positionWorld.x, positionWorld.z.negate());
    const cell = place.sub(this.#southwest).div(this.#spacing);
    const rise = this.#rises.sample(cell.add(0.5).div(this.#points)).xy;
    return rise.mul(this.#beyond(cell).oneMinus());
  }
}
