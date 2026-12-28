/** Draws trees and shrubs, which sway in the wind (#63). */
import {
  Fn,
  asin,
  atan,
  attribute,
  cameraPosition,
  cos,
  exp,
  float,
  fract,
  length,
  max,
  min,
  mix,
  positionGeometry,
  positionPrevious,
  normalGeometry,
  round,
  screenCoordinate,
  sin,
  smoothstep,
  texture,
  transformNormalToView,
  varying,
  varyingProperty,
  vec2,
  vec3,
  dot,
} from 'three/tsl';
import {
  DoubleSide,
  Frustum,
  Group,
  InstancedBufferAttribute,
  InstancedBufferGeometry,
  Matrix4,
  Mesh,
  MeshStandardNodeMaterial,
  PlaneGeometry,
} from 'three/webgpu';
import type { BufferGeometry, Node, PerspectiveCamera, WebGPURenderer } from 'three/webgpu';

import type { FlowNodes } from './flow-nodes.ts';
import { foliage } from './foliage.ts';
import type { Foliage, PlantColors } from './foliage.ts';
import { HALF_VIEW, VIEWS, impostorOf } from './impostors.ts';
import type { Impostor } from './impostors.ts';
import { plantShape } from './shapes.ts';
import { sprayPicture } from './sprays.ts';
import { GOES_OVER, Stand } from './stand.ts';
import type { TreeQuality } from './stand.ts';
import type { Growing, Plant, PlantKind } from './woods.ts';

type Float = Node<'float'>;
type Vec2 = Node<'vec2'>;
type Vec3 = Node<'vec3'>;

/** The most plants of a kind drawn in one way. */
const MOST = 32_768;
/** The parts of a card, one above the other, so that it bends as the plant does. */
const CARD_ROWS = 5;
/** How far the top of a plant leans in a strong wind, in parts of its height; and which wind gets most of the way. */
const LEAN = { most: 0.18, windMS: 17 } as const;
/** How much of its lean a plant swings back and forth. */
const SWING = 0.35;
/** How far leaves flutter, in parts of the plant's height in a wind of 10 m/s, and how often in a second. */
const FLUTTER = { share: 0.012, hz: 1.9 } as const;

/** A plant as the graphics card knows it. */
interface Standing {
  /** On the screen's axes. */
  readonly foot: Vec3;
  readonly heightM: Float;
  readonly turnRad: Float;
  /** Its own number from 0 to 1. */
  readonly own: Float;
}

function standing(): Standing {
  const stand = attribute<'vec4'>('stand', 'vec4');
  const own = attribute<'vec2'>('own', 'vec2');
  return { foot: stand.xyz, heightM: stand.w, turnRad: own.x, own: own.y };
}

/** `place` turned about the vertical by `angle`, from x toward z. */
function turned(place: Vec3, angle: Float): Vec3 {
  const [c, s] = [cos(angle), sin(angle)];
  return vec3(place.x.mul(c).sub(place.z.mul(s)), place.y, place.x.mul(s).add(place.z.mul(c)));
}

/**
 * Swings per second of a conifer, Eq. (WASH-4): Moore and Maguire's 0.0948 + 3.4317 D / H², whose trunk is as many
 * centimeters thick as 1.5 times its height in meters.
 */
function swingsPerSecond(heightM: Float): Float {
  return float(5.15).div(heightM).add(0.095);
}

/** How far the wind moves a point that is `up` plant heights above the foot, on the screen's axes. */
function swayed(flow: FlowNodes, { foot, heightM, own }: Standing, up: Float, leaf: Vec3): Vec3 {
  const air = flow.at(vec2(foot.x, foot.z.negate())).toVar();
  const speed = length(air).toVar();
  const lean = exp(speed.div(LEAN.windMS).pow(2).negate()).oneMinus().mul(LEAN.most);
  const swing = sin(
    flow.time
      .mul(swingsPerSecond(heightM))
      .add(own)
      .mul(2 * Math.PI),
  );
  const along = lean.mul(swing.mul(SWING).add(1)).mul(max(up, 0).pow(2));
  const [east, north] = [air.x, air.y].map((part) => part.div(max(speed, 1e-3)));
  const down = along.pow(2).negate();
  const beat = sin(
    flow.time
      .mul(FLUTTER.hz)
      .add(leaf.y)
      .add(own)
      .mul(2 * Math.PI),
  );
  const flutter = beat
    .mul(leaf.x)
    .mul(min(speed.div(10), 1.5))
    .mul(FLUTTER.share);
  const bend = vec3((east ?? air.x).mul(along), down, (north ?? air.y).mul(along).negate());
  return bend.add(vec3(flutter.mul(0.5), flutter, flutter.mul(0.5))).mul(heightM);
}

/** An even mix of points: for each of the screen's points another number from 0 to 1. */
function dither(): Float {
  return fract(fract(dot(screenCoordinate.xy, vec2(0.06711056, 0.00583715))).mul(52.9829189));
}

/** How far a plant has gone over to being drawn from afar, 0 to 1. */
function goneOver(foot: Vec3, endM: number): Float {
  return smoothstep(endM * GOES_OVER, endM, length(foot.sub(cameraPosition)));
}

/** Each plant is a little lighter or darker, and yellower or greener, than the next. */
function tint({ own }: Standing): Vec3 {
  return mix(vec3(0.85, 0.9, 0.85), vec3(1.2, 1.1, 0.95), fract(own.mul(7.13)));
}

/** A plant's own shape as a material moves it. */
function wholeMaterial(flow: FlowNodes, surface: Foliage, endM: number): MeshStandardNodeMaterial {
  const plant = standing();
  const material = new MeshStandardNodeMaterial({ side: DoubleSide });
  material.positionNode = Fn((): Vec3 => {
    const own = turned(positionGeometry.mul(plant.heightM), plant.turnRad);
    const leaf = attribute<'vec3'>('leaf', 'vec3');
    const place = plant.foot
      .add(own)
      .add(swayed(flow, plant, positionGeometry.y, leaf))
      .toVar();
    positionPrevious.assign(place);
    return place;
  })();
  material.colorNode = surface.color.mul(varying(tint(plant)));
  material.normalNode = transformNormalToView(varying(turned(normalGeometry, plant.turnRad)));
  const gone = varying(goneOver(plant.foot, endM));
  material.maskNode = surface.isThere.and(dither().greaterThanEqual(gone));
  material.maskShadowNode = surface.isThere;
  material.roughnessNode = float(0.9);
  return material;
}

/** Which of its pictures a plant shows, and where its card is. */
interface Facing {
  /** The picture's column and row. */
  readonly view: Vec2;
  /** From the foot, in plant heights. */
  readonly place: Vec3;
  /** How far the plant in the picture is turned, in radians. */
  readonly turnRad: Float;
}

/** Turns the card of a plant to the camera. Its corners are at ±1. */
function faced({ foot, heightM, turnRad }: Standing): Facing {
  const from = cameraPosition.sub(foot.add(vec3(0, heightM.mul(0.5), 0))).toVar();
  const around = atan(from.z, from.x);
  const above = asin(from.y.div(max(length(from), 1e-3)));
  const step = (2 * Math.PI) / VIEWS.sides;
  const side = round(around.sub(turnRad).div(step));
  const row = min(max(round(above.div(VIEWS.stepRad)), 0), VIEWS.heights - 1);
  const rise = row.mul(VIEWS.stepRad);
  const corner = positionGeometry.xy.mul(HALF_VIEW);
  // To the right and up in the picture, seen from the camera's side.
  const right = vec3(sin(around), 0, cos(around).negate());
  const up = vec3(
    cos(around).mul(sin(rise)).negate(),
    cos(rise),
    sin(around).mul(sin(rise)).negate(),
  );
  return {
    view: vec2(side.mod(VIEWS.sides), row),
    place: right
      .mul(corner.x)
      .add(up.mul(corner.y))
      .add(vec3(0, 0.5, 0)),
    turnRad: around.sub(side.mul(step)),
  };
}

/** A plant's pictures on a card that faces the camera. */
function flatMaterial(
  flow: FlowNodes,
  { color, facing }: Impostor,
  { wholeM, reachM }: TreeQuality,
): MeshStandardNodeMaterial {
  const plant = standing();
  const inPicture = varyingProperty('vec2', 'plantPicture');
  const turn = varyingProperty('float', 'plantTurn');
  const material = new MeshStandardNodeMaterial({ side: DoubleSide });
  material.positionNode = Fn((): Vec3 => {
    const { view, place, turnRad } = faced(plant);
    const share = positionGeometry.xy.mul(0.5).add(0.5);
    const seen = view.add(share).div(vec2(VIEWS.sides, VIEWS.heights));
    // What the graphics card has drawn begins above.
    inPicture.assign(vec2(seen.x, seen.y.oneMinus()));
    turn.assign(turnRad);
    const still = vec3(0, 0, 0);
    const own = place.mul(plant.heightM).add(swayed(flow, plant, place.y, still));
    const world = plant.foot.add(own).toVar();
    positionPrevious.assign(world);
    return world;
  })();
  const seen = texture(color, inPicture).toVar();
  // Where a picture gets small, thin leaves are lost between its points.
  const cover = max(seen.w, 1e-3);
  material.colorNode = seen.xyz.div(cover).mul(varying(tint(plant)));
  const own = texture(facing, inPicture).xyz.div(cover).mul(2).sub(1).normalize();
  material.normalNode = transformNormalToView(turned(own, turn));
  const gone = varying(goneOver(plant.foot, wholeM));
  const left = varying(goneOver(plant.foot, reachM));
  const even = dither();
  material.maskNode = cover
    .greaterThan(0.3)
    .and(even.lessThan(gone))
    .and(even.greaterThanEqual(left));
  material.roughnessNode = float(0.9);
  return material;
}

/** Draws one kind of plant in one way. */
class Copies {
  readonly mesh: Mesh<BufferGeometry, MeshStandardNodeMaterial>;
  readonly #stand = new InstancedBufferAttribute(new Float32Array(MOST * 4), 4);
  readonly #own = new InstancedBufferAttribute(new Float32Array(MOST * 2), 2);
  readonly #geometry = new InstancedBufferGeometry();

  constructor(shape: BufferGeometry, material: MeshStandardNodeMaterial) {
    for (const [name, values] of Object.entries(shape.attributes)) {
      this.#geometry.setAttribute(name, values);
    }
    this.#geometry.setIndex(shape.index);
    this.#geometry.setAttribute('stand', this.#stand);
    this.#geometry.setAttribute('own', this.#own);
    this.#geometry.instanceCount = 0;
    this.mesh = new Mesh(this.#geometry, material);
    this.mesh.visible = false;
    this.mesh.frustumCulled = false;
    this.mesh.receiveShadow = true;
  }

  show(plants: readonly Plant[]): void {
    const count = Math.min(plants.length, MOST);
    plants.slice(0, MOST).forEach(({ northM, eastM, groundM, heightM, turnRad }, index) => {
      this.#stand.setXYZW(index, eastM, groundM, -northM, heightM);
      this.#own.setXY(index, turnRad, fraction(northM * 0.731 + eastM * 0.377));
    });
    this.#stand.needsUpdate = true;
    this.#own.needsUpdate = true;
    this.#geometry.instanceCount = count;
    this.mesh.visible = count > 0;
  }
}

/** The part of a number behind its point. */
function fraction(value: number): number {
  return value - Math.floor(value);
}

/** Both ways to draw a kind of plant. */
type Drawn = Readonly<Record<'whole' | 'flat', Copies>>;

/** Gets ready to draw plants of this `kind`, close by and from afar. */
export function drawn(
  renderer: WebGPURenderer,
  flow: FlowNodes,
  kind: PlantKind,
  colors: PlantColors,
  quality: TreeQuality,
): Drawn {
  const shape = plantShape(kind);
  const surface = foliage(sprayPicture(), colors[kind], colors.bark);
  const whole = new Copies(shape, wholeMaterial(flow, surface, quality.wholeM));
  whole.mesh.castShadow = true;
  const pictures = impostorOf(renderer, shape, surface);
  const flat = new Copies(
    new PlaneGeometry(2, 2, 1, CARD_ROWS),
    flatMaterial(flow, pictures, quality),
  );
  return { whole, flat };
}

export class Trees {
  readonly group = new Group();
  readonly #quality: TreeQuality;
  readonly #drawn: Readonly<Record<PlantKind, Drawn>>;
  #stand: Stand | undefined;

  constructor(
    renderer: WebGPURenderer,
    flow: FlowNodes,
    colors: PlantColors,
    quality: TreeQuality,
  ) {
    this.#quality = quality;
    this.#drawn = {
      pine: drawn(renderer, flow, 'pine', colors, quality),
      shrub: drawn(renderer, flow, 'shrub', colors, quality),
    };
    for (const { whole, flat } of Object.values(this.#drawn)) {
      this.group.add(whole.mesh, flat.mesh);
    }
  }

  /** Has the plants grow on `ground` from now on. */
  growOn(ground: Growing): void {
    this.#stand = new Stand(ground, this.#quality);
  }

  /** Chooses the plants that `camera` sees. */
  look(camera: PerspectiveCamera): void {
    camera.updateMatrixWorld();
    const seen = new Frustum().setFromProjectionMatrix(
      new Matrix4().multiplyMatrices(camera.projectionMatrix, camera.matrixWorldInverse),
      camera.coordinateSystem,
      camera.reversedDepth,
    );
    const shown = this.#stand?.shown(camera.position, seen);
    for (const kind of ['pine', 'shrub'] as const) {
      this.#drawn[kind].whole.show(shown?.[kind].whole ?? []);
      this.#drawn[kind].flat.show(shown?.[kind].flat ?? []);
    }
  }
}
