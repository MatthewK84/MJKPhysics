/** Draws the dust and the spray of `raised.ts`, one small cloud for each part of a ring (#67). */
import {
  Fn,
  attribute,
  cameraPosition,
  cameraViewMatrix,
  clamp,
  cos,
  exp,
  float,
  hash,
  int,
  length,
  max,
  min,
  mix,
  pow,
  select,
  sin,
  smoothstep,
  transformNormalToView,
  uint,
  uniformArray,
  varyingProperty,
  vec2,
  vec3,
  vec4,
} from 'three/tsl';
import {
  InstancedBufferAttribute,
  InstancedBufferGeometry,
  Mesh,
  MeshStandardNodeMaterial,
  PlaneGeometry,
  Vector4,
} from 'three/webgpu';
import type { Color, Node } from 'three/webgpu';

import type { Ground } from '../ground/ground.ts';
import { besidePaved } from '../ground/marks.ts';
import { unevenAt } from '../ground/sampling.ts';
import { coverOf } from '../ground/surface.ts';
import type { Patchy } from '../ground/surface.ts';
import { DUST, EVERY_S, LASTS_S, MOST_RINGS, SPRAY } from './raised.ts';
import type { Ring } from './raised.ts';
import { dustRateNode, outNode, ringEndNode, sprayRateNode } from './raised-nodes.ts';
import { WALL_JET } from './wash.ts';

type Float = Node<'float'>;
type Vec2 = Node<'vec2'>;
type Vec3 = Node<'vec3'>;

/** How much work goes into dust and spray. */
export interface RaisedQuality {
  /** Small clouds in each ring. */
  readonly clouds: number;
}

/** What is raised has the colors of what it comes from. */
export interface RaisedColors {
  readonly soil: Color;
  readonly paint: Color;
}

/** How dusty other ground is than bare soil: grass holds it, and there is little on concrete. */
const DUSTY = { grown: 0.03, paved: 0.01 } as const;
/** Dry dust is lighter than the soil it comes from, by this share of the way to white. */
const LIGHTER = 0.25;
/** What the parts of a ring share of the speed of the wash: slowest near the ground. */
const SHARE = { least: 0.3, more: 0.6 } as const;
/**
 * A small cloud's radius: at first, over about the distance to where it begins, and then for each meter
 * it has gone and each second. The jet over the ground gets as thick, and carries the clouds up.
 */
const RADIUS = { first: 0.35, more: 0.4, perM: 0.15, perS: 0.03 } as const;
const RISES = 0.3;
/** Thinner than this a small cloud is left out. */
const THINNEST = 0.001;
/** How much of its size a small cloud's own patches have. */
const PATCH = { sizes: 0.7, strength: 1.6 } as const;

/** A part of a ring as it is now. */
interface Part {
  /** Its middle, on the screen's axes. */
  readonly middle: Vec3;
  readonly radius: Float;
  /** How much light its middle stops: the exponent of what comes through. */
  readonly thick: Float;
  readonly isSpray: Node<'bool'>;
}

/** A square around each small cloud. */
function squares(most: number): InstancedBufferGeometry {
  const { index, attributes } = new PlaneGeometry(2, 2);
  const geometry = new InstancedBufferGeometry();
  geometry.setIndex(index);
  for (const [name, values] of Object.entries(attributes)) {
    geometry.setAttribute(name, values);
  }
  const numbers = Float32Array.from({ length: most }, (_, own) => own);
  geometry.setAttribute('own', new InstancedBufferAttribute(numbers, 1));
  return geometry;
}

export class Raising {
  readonly mesh: Mesh;
  /** Where the corners of the small clouds are. */
  readonly position: Vec3;
  /** The exponent of the light that comes through at each point of the picture. */
  readonly thickness: Float;
  readonly #clouds: number;
  readonly #ground: Ground;
  readonly #geometry: InstancedBufferGeometry;
  /** Each ring's middle to the east and to the north, where its air is fastest, and how fast. */
  readonly #washes = Array.from({ length: MOST_RINGS }, () => new Vector4());
  /** Each ring's age, its number, and the wind to the east and to the north. */
  readonly #ages = Array.from({ length: MOST_RINGS }, () => new Vector4());
  readonly #washNodes = uniformArray<'vec4'>(this.#washes, 'vec4');
  readonly #ageNodes = uniformArray<'vec4'>(this.#ages, 'vec4');
  readonly #within = varyingProperty('vec2', 'raisedWithin');
  readonly #thick = varyingProperty('float', 'raisedThick');
  readonly #above = varyingProperty('float', 'raisedAbove');
  readonly #white = varyingProperty('float', 'raisedWhite');
  readonly #own = varyingProperty('float', 'raisedOwn');

  constructor(ground: Ground, { soil, paint }: RaisedColors, { clouds }: RaisedQuality) {
    this.#clouds = clouds;
    this.#ground = ground;
    this.#geometry = squares(MOST_RINGS * clouds);
    const material = new MeshStandardNodeMaterial({ transparent: true, depthWrite: false });
    this.position = this.#positionNode();
    material.positionNode = this.position;
    this.thickness = this.#thicknessNode();
    const dry = soil.clone().lerp(paint, LIGHTER);
    material.colorNode = mix(
      vec3(dry.r, dry.g, dry.b),
      vec3(paint.r, paint.g, paint.b),
      this.#white,
    );
    material.opacityNode = exp(this.thickness.negate()).oneMinus();
    material.normalNode = transformNormalToView(vec3(0, 1, 0));
    material.roughnessNode = float(1);
    this.mesh = new Mesh(this.#geometry, material);
    this.mesh.frustumCulled = false;
    this.mesh.visible = false;
  }

  /** Has the air be full of `rings` from the next picture on. */
  show(rings: readonly Ring[]): void {
    rings.slice(-MOST_RINGS).forEach(({ number, ageS, wash, windMS }, index) => {
      const [north, east] = wash.at;
      this.#washes[index]?.set(east, north, wash.peakM, wash.peakMS);
      this.#ages[index]?.set(ageS, number, windMS[1], windMS[0]);
    });
    this.#geometry.instanceCount = Math.min(rings.length, MOST_RINGS) * this.#clouds;
    this.mesh.visible = rings.length > 0;
  }

  /** Where a part of a ring is, and how much light it stops. */
  #part(): Part {
    const own = int(attribute<'float'>('own', 'float').add(0.5));
    const ring = own.div(int(this.#clouds));
    const inRing = own.mod(int(this.#clouds));
    const wash = this.#washNodes.element(ring).toVar();
    const { x: age, y: number, zw: wind } = this.#ageNodes.element(ring).toVar();
    const key = uint(number)
      .mul(uint(73856093))
      .bitXor(uint(inRing).mul(uint(19349663)));
    const random = (which: number): Float => hash(key.add(uint(which * 6469))).toVar();
    this.#own.assign(random(5));
    const { z: peakM, w: peakMS } = wash;
    const angle = float(inRing)
      .add(random(0))
      .mul((2 * Math.PI) / this.#clouds);
    const toward = vec2(cos(angle), sin(angle)).toVar();
    const wide = ringEndNode(peakMS).sub(1).mul(peakM).toVar();
    // More of them begin where the air is fastest. There each stands for less of the ground.
    const far = random(1);
    const from = peakM.add(wide.mul(far).mul(far)).toVar();
    const speed = peakMS.mul(pow(from.div(peakM), -WALL_JET.power)).toVar();
    const share = random(2).mul(SHARE.more).add(SHARE.least);
    const gone = max(outNode(wash, from, share, age).sub(from), 0).toVar();
    const place = wash.xy
      .add(toward.mul(from.add(gone)))
      .add(wind.mul(age))
      .toVar();
    const first = random(3).mul(RADIUS.more).add(RADIUS.first).mul(from.mul(peakM).sqrt());
    const radius = first.add(gone.mul(RADIUS.perM)).add(age.mul(RADIUS.perS)).toVar();
    const up = radius.mul(0.6).add(gone.mul(RISES).mul(random(4)));
    const { stops, isSpray } = this.#raisedAt(wash.xy.add(toward.mul(from)).toVar(), speed, age);
    const area = from
      .mul(2 * Math.PI)
      .mul(wide)
      .mul(far.mul(2));
    const each = area.mul(EVERY_S / this.#clouds);
    // The light stopped by all of it, spread as (1 − (r / radius)²)², is 3 / (π radius²) in the middle.
    const middle = stops
      .mul(each)
      .mul(3 / Math.PI)
      .div(radius.mul(radius));
    const height = this.#ground.heightAt(place).add(up);
    const ending = smoothstep(LASTS_S, 0.7 * LASTS_S, age);
    return {
      middle: vec3(place.x, height, place.y.negate()),
      radius,
      thick: middle.mul(ending),
      isSpray,
    };
  }

  /** What air of `speed` raises from the ground at `place`, `age` later: the light it stops, in m²/(m² s). */
  #raisedAt(
    place: Vec2,
    speed: Float,
    age: Float,
  ): { readonly stops: Float; readonly isSpray: Node<'bool'> } {
    const patchy: Patchy = (sizeM) => unevenAt(this.#ground.photos, sizeM, place);
    const lay = this.#ground.layAt(place);
    const { soil, water } = coverOf(patchy, lay);
    const isPaved = besidePaved(place).lessThanEqual(0).and(lay.paving.greaterThan(0.5));
    const dusty = select(isPaved, float(DUSTY.paved), max(soil, DUSTY.grown));
    const isSpray = water.greaterThan(0.5);
    const left = (staysS: number): Float => exp(age.div(-staysS));
    const spray = sprayRateNode(speed).mul(left(SPRAY.staysS)).mul(SPRAY.stopsM2);
    const dust = dustRateNode(speed).mul(dusty).mul(left(DUST.staysS)).mul(DUST.stopsM2);
    return { stops: select(isSpray, spray, dust), isSpray };
  }

  /** Where each corner of the squares is. It also sets what the points between them need. */
  #positionNode(): Vec3 {
    const placed = Fn((): Vec3 => {
      const { middle, radius, thick, isSpray } = this.#part();
      const center = middle.toVar();
      const corner = attribute<'vec3'>('position', 'vec3').xy;
      // A direction on the picture, as one in the scene.
      const across = vec4(corner, 0, 0).mul(cameraViewMatrix).xyz;
      // One that the camera is in would cover all of the picture.
      const away = length(center.sub(cameraPosition));
      const near = smoothstep(radius.mul(0.5), radius.mul(2), away);
      const shown = thick.mul(near).toVar();
      const size = select(shown.greaterThan(THINNEST), radius, float(0)).toVar();
      const offset = across.mul(size).toVar();
      this.#within.assign(corner);
      this.#thick.assign(shown);
      this.#white.assign(select(isSpray, float(1), float(0)));
      const ground = this.#ground.heightAt(vec2(center.x, center.z.negate()));
      this.#above.assign(center.y.add(offset.y).sub(ground).div(max(radius, 1e-3)));
      return center.add(offset);
    });
    return placed();
  }

  #thicknessNode(): Float {
    const inside = clamp(this.#within.dot(this.#within).oneMinus(), 0, 1);
    const at = this.#within.mul(PATCH.sizes).add(vec2(this.#own.mul(61), this.#own.mul(37)));
    const patch = unevenAt(this.#ground.photos, 1, at).mul(PATCH.strength).add(1);
    // It goes over into the ground without an edge.
    const above = smoothstep(0, 0.6, this.#above);
    return this.#thick.mul(inside.mul(inside)).mul(max(patch, 0)).mul(min(above, 1));
  }
}
