/**
 * Grass around the camera, blade by blade (#63).
 *
 * The ground is cut into squares of blades, and each square is drawn from the same triangles. A blade's
 * place, height and color follow from its number in the grid, so it is the same blade whenever the camera
 * comes back. A square of the next level has a quarter of the blades. Toward the end of a level the other
 * three quarters sink into the ground, so nothing jumps.
 */
import {
  Fn,
  attribute,
  cameraPosition,
  clamp,
  cos,
  exp,
  float,
  hash,
  int,
  length,
  max,
  mix,
  mod,
  positionGeometry,
  positionPrevious,
  sin,
  smoothstep,
  transformNormalToView,
  uint,
  varyingProperty,
  vec2,
  vec3,
} from 'three/tsl';
import {
  Box3,
  DoubleSide,
  Float32BufferAttribute,
  Frustum,
  InstancedBufferAttribute,
  InstancedBufferGeometry,
  Matrix4,
  Mesh,
  MeshStandardNodeMaterial,
  Vector3,
} from 'three/webgpu';
import type { Color, Node, PerspectiveCamera } from 'three/webgpu';

import type { Ground } from '../ground/ground.ts';
import { unevenAt } from '../ground/sampling.ts';
import { coverOf, grassColor } from '../ground/surface.ts';
import type { Patchy } from '../ground/surface.ts';
import { MOVES_FROM, lastLevelAround, split } from '../terrain/levels.ts';
import type { Eye, LevelPlan, Patch } from '../terrain/levels.ts';
import type { FlowNodes } from './flow-nodes.ts';

type Float = Node<'float'>;
type Vec2 = Node<'vec2'>;
type Vec3 = Node<'vec3'>;

/** How finely the grass is drawn. */
export interface GrassQuality {
  /** From one blade to the next where they are closest, in meters. */
  readonly spacingM: number;
  /** How far that goes, in blades. Each level after it goes twice as far. */
  readonly reach: number;
  readonly levels: number;
}

/** Blades along each side of a square, a power of 2. */
const SIDE = 32;
/** The most squares in one picture. */
const MOST = 2048;
/** What a square needs to be told: its southwest corner, its blades' spacing, and whether it is of the last level. */
const NUMBERS = 4;
/** Along a blade, from its root to its tip: the share of its height and of its width. */
const OUTLINE = [
  [0, -1],
  [0, 1],
  [0.5, -0.8],
  [0.5, 0.8],
  [1, 0],
] as const;
const TRIANGLES = [0, 1, 3, 0, 3, 2, 2, 3, 4] as const;

/** A blade of mown grass, in meters, and how much taller some are. */
const BLADE = { heightM: 0.06, tallerM: 0.05, widthM: 0.006 } as const;
/** From afar a blade is drawn this wide for each meter of distance, so that it does not flicker. */
const WIDTH_PER_M = 0.0012;
/** How far a blade leans without wind, in radians, at most. */
const LEAN = 0.5;
/** How far the wind bends one at most, in radians, and the wind that gets most of the way. */
const BEND = { most: 1.3, windMS: 7 } as const;
/** How a bent blade trembles: a share of its bend, and turns per second. */
const TREMBLE = { share: 0.12, hz: 2.6 } as const;

/** The blades of one square: `position` has a blade's column, its height share and its row. */
function squareOfBlades(): InstancedBufferGeometry {
  const line = Array.from({ length: SIDE }, (_, index) => index);
  const blades = line.flatMap((row) => line.map((column) => [column, row] as const));
  const points = blades.flatMap(([column, row]) =>
    OUTLINE.flatMap(([share]) => [column, share, row]),
  );
  const sides = blades.flatMap(() => OUTLINE.map(([, side]) => side));
  const triangles = blades.flatMap((_, blade) =>
    TRIANGLES.map((corner) => blade * OUTLINE.length + corner),
  );
  const geometry = new InstancedBufferGeometry();
  geometry.setAttribute('position', new Float32BufferAttribute(points, 3));
  geometry.setAttribute('side', new Float32BufferAttribute(sides, 1));
  geometry.setIndex(triangles);
  geometry.instanceCount = 0;
  return geometry;
}

/** A blade: where it stands, and what is its own. */
interface Blade {
  readonly root: Vec2;
  /** Four numbers from 0 to 1. */
  readonly own: readonly [Float, Float, Float, Float];
  /** 1 as it grows, 0 where it has sunk into the ground. */
  readonly grown: Float;
  /** How much wider it is than one near the camera. */
  readonly wider: Float;
}

export class Grass {
  readonly mesh: Mesh;
  /** Where each point of a blade is. */
  readonly position: Vec3;
  readonly #plan: LevelPlan;
  readonly #spacingM: number;
  readonly #squares = new InstancedBufferAttribute(new Float32Array(MOST * NUMBERS), NUMBERS);
  readonly #geometry = squareOfBlades();
  readonly #ground: Ground;
  readonly #flow: FlowNodes;
  readonly #color = varyingProperty('vec3', 'bladeColor');
  readonly #facing = varyingProperty('vec3', 'bladeFacing');

  constructor(ground: Ground, flow: FlowNodes, color: Color, quality: GrassQuality) {
    const { spacingM, reach, levels } = quality;
    this.#plan = { side: SIDE, reach, levels };
    this.#spacingM = spacingM;
    this.#ground = ground;
    this.#flow = flow;
    this.#geometry.setAttribute('square', this.#squares);
    const material = new MeshStandardNodeMaterial({ side: DoubleSide });
    this.position = this.#positionNode(color);
    material.positionNode = this.position;
    material.colorNode = this.#color;
    material.normalNode = transformNormalToView(this.#facing.normalize());
    material.roughnessNode = float(0.85);
    this.mesh = new Mesh(this.#geometry, material);
    this.mesh.receiveShadow = true;
    this.mesh.frustumCulled = false;
  }

  /** Chooses the squares that `camera` sees, which has to be done before each picture. */
  look(camera: PerspectiveCamera): void {
    camera.updateMatrixWorld();
    const { x, y, z } = camera.position;
    const { land } = this.#ground;
    const eye: Eye = {
      row: -z / this.#spacingM,
      column: x / this.#spacingM,
      above: Math.abs(y - land.heightM(-z, x)) / this.#spacingM,
    };
    const seen = new Frustum().setFromProjectionMatrix(
      new Matrix4().multiplyMatrices(camera.projectionMatrix, camera.matrixWorldInverse),
      camera.coordinateSystem,
      camera.reversedDepth,
    );
    const isSeen = (patch: Patch, width: number): boolean =>
      seen.intersectsBox(this.#box(patch, width));
    const last = lastLevelAround(this.#plan, eye);
    const shown = split(this.#plan, last, eye, isSeen).slice(0, MOST);
    shown.forEach(({ row, column, level }, index) => {
      this.#squares.setXYZW(index, column, row, 2 ** level, 0);
    });
    this.#squares.needsUpdate = true;
    this.#geometry.instanceCount = shown.length;
    this.mesh.visible = shown.length > 0;
  }

  /** A box around a square. */
  #box({ row, column }: Patch, width: number): Box3 {
    const [south, west] = [row * this.#spacingM, column * this.#spacingM];
    const wide = width * this.#spacingM;
    const { land } = this.#ground;
    const heights = [0, wide].flatMap((up) =>
      [0, wide].map((right) => land.heightM(south + up, west + right)),
    );
    const tall = BLADE.heightM + BLADE.tallerM + wide / 10;
    return new Box3(
      new Vector3(west - tall, Math.min(...heights) - wide / 10, -south - wide - tall),
      new Vector3(west + wide + tall, Math.max(...heights) + tall, -south + tall),
    );
  }

  /** The blade that a point belongs to. */
  #blade(): Blade {
    const square = attribute<'vec4'>('square', 'vec4');
    const inSquare = positionGeometry.xz;
    const cell = square.xy.add(inSquare.mul(square.z)).toVar();
    const [column, row] = [int(cell.x).toUint(), int(cell.y).toUint()];
    const key = column.mul(uint(73856093)).bitXor(row.mul(uint(19349663)));
    const random = (which: number): Float => hash(key.add(uint(which * 6469))).toVar();
    const own = [random(0), random(1), random(2), random(3)] as const;
    const root = cell
      .add(vec2(own[0], own[1]).sub(0.5).mul(square.z).mul(0.9))
      .mul(this.#spacingM)
      .toVar();
    // Every other blade of every other row goes on in the next level.
    const odd = max(mod(inSquare.x, 2), mod(inSquare.y, 2));
    const level = this.#ending(root, square.z);
    const isLast = square.z.greaterThan(2 ** (this.#plan.levels - 1) - 0.5);
    const stays = isLast.select(float(0), odd.oneMinus());
    return {
      root,
      own,
      grown: mix(level.oneMinus(), float(1), stays),
      wider: square.z.pow(0.75).mul(
        level
          .mul(stays)
          .mul(2 ** 0.75 - 1)
          .add(1),
      ),
    };
  }

  /** How far a blade is on its way to the next level: 0 to 1. */
  #ending(root: Vec2, scale: Float): Float {
    const place = vec3(root.x, this.#ground.heightAt(root), root.y.negate());
    const end = scale.mul(this.#plan.reach * this.#spacingM);
    return smoothstep(end.mul(MOVES_FROM), end, length(place.sub(cameraPosition)));
  }

  /** Which way a blade leans, and how far, in radians: by itself and in the wind. */
  #lean(root: Vec2, [, , turn, stiff]: Blade['own']): Vec2 {
    const air = this.#flow.at(root).toVar();
    const speed = length(air).toVar();
    const most = exp(speed.div(BEND.windMS).pow(2).negate()).oneMinus().mul(BEND.most);
    const phase = this.#flow.time
      .mul(TREMBLE.hz)
      .add(turn)
      .mul(2 * Math.PI);
    const tremble = sin(phase).mul(TREMBLE.share).add(1);
    const bend = most.mul(stiff.mul(0.5).add(0.75)).mul(tremble);
    const angle = turn.mul(2 * Math.PI);
    const alone = vec2(cos(angle), sin(angle)).mul(stiff.mul(LEAN));
    return alone.add(air.div(max(speed, 1e-3)).mul(bend));
  }

  /** Where each point is, on the screen's axes. It also sets the blade's color and which way it faces. */
  #positionNode(color: Color): Vec3 {
    const placed = Fn((): Vec3 => {
      const { root, own, grown, wider } = this.#blade();
      const patchy: Patchy = (sizeM) => unevenAt(this.#ground.photos, sizeM, root);
      const lay = this.#ground.layAt(root);
      const { soil, forest, rock } = coverOf(patchy, lay);
      const open = soil.oneMinus().mul(forest.mul(0.7).oneMinus()).mul(rock.oneMinus());
      const tall = own[3].mul(BLADE.tallerM).add(BLADE.heightM);
      const height = tall
        .mul(grown)
        .mul(smoothstep(0.25, 0.7, open))
        .toVar();
      const lean = this.#lean(root, own).toVar();
      const angle = clamp(length(lean), 1e-3, 1.5).toVar();
      const toward = lean.div(max(length(lean), 1e-3)).toVar();
      // A blade bends into a part of a circle.
      const share = positionGeometry.y;
      const turned = angle.mul(share);
      const across = cos(turned).oneMinus().div(angle).mul(height);
      const up = sin(turned).div(angle).mul(height);
      const foot = vec3(root.x, this.#ground.heightAt(root), root.y.negate()).toVar();
      const away = length(foot.sub(cameraPosition));
      const wide = max(wider.mul(BLADE.widthM), away.mul(WIDTH_PER_M));
      const facing = own[2].mul(2 * Math.PI);
      const side = vec2(cos(facing), sin(facing)).mul(attribute<'float'>('side', 'float'));
      const isThere = height.greaterThan(0.004).select(float(0.5), float(0));
      const flat = toward.mul(across).add(side.mul(wide).mul(isThere)).toVar();
      const place = foot.add(vec3(flat.x, up, flat.y.negate())).toVar();
      this.#paint(color, patchy, share, own);
      const outward = vec3(sin(facing), 0, cos(facing)).mul(0.25);
      this.#facing.assign(vec3(lay.rise.x.negate(), 1, lay.rise.y).normalize().add(outward));
      positionPrevious.assign(place);
      return place;
    });
    return placed();
  }

  /** The color of a blade: that of the grass there, darker at the root and lighter at the tip. */
  #paint(color: Color, patchy: Patchy, share: Float, [one, , , two]: Blade['own']): void {
    const along = share.mul(0.9).add(0.6);
    const lighter = one.mul(0.4).add(0.8);
    // Some blades are dry.
    const dry = vec3(1.5, 1.15, 0.8);
    const tint = mix(vec3(1, 1, 1), dry, smoothstep(0.8, 1, two));
    this.#color.assign(grassColor(color, patchy).mul(along).mul(lighter).mul(tint));
  }
}
