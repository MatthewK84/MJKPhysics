/** Every arrow of a picture, in two draws: the shafts, then the heads (#41). */
import {
  ConeGeometry,
  CylinderGeometry,
  Group,
  InstancedMesh,
  Matrix4,
  MeshBasicNodeMaterial,
  Quaternion,
  Vector3,
} from 'three/webgpu';
import type { BufferGeometry, Color } from 'three/webgpu';
import { diffuseColor } from 'three/tsl';

/** Sizes over the vehicle's span. */
const SHAFT_RADIUS = 0.006;
const HEAD_RADIUS = 0.02;
const HEAD_LENGTH = 0.055;
/** A dark edge, so that an arrow shows on concrete, grass and sky alike. */
const EDGE = 0.003;
/** A shorter arrow would be a dot that points nowhere. */
const LEAST_LENGTH = 0.01;
/** In a shorter arrow than this many heads, everything is smaller. */
const WHOLE_HEADS = 2;
const SIDES = 16;
/** An arrow with two heads, edge and color apart. */
const PARTS_EACH = 4;
const UP = new Vector3(0, 1, 0);

/** An arrow from `from`, on the screen's axes, as long as `vector`. */
export interface Arrow {
  readonly from: Vector3;
  readonly vector: Vector3;
  readonly color: Color;
  /** A moment has two heads: it turns about the arrow, right-handed. */
  readonly heads: 1 | 2;
}

/** Drawn over everything, in the order it is given, and never lit. */
export function overlayMaterial(): MeshBasicNodeMaterial {
  const material = new MeshBasicNodeMaterial({ depthTest: false, depthWrite: false });
  material.transparent = true;
  material.fog = false;
  // A saturated color is less than no light of another primary, which three.js would make zero.
  material.outputNode = diffuseColor;
  return material;
}

/** Many of one shape, which stands on its base at the origin, 1 m high and 1 m in radius. */
class Pieces {
  readonly mesh: InstancedMesh;
  readonly #matrix = new Matrix4();
  readonly #scale = new Vector3();

  constructor(shape: BufferGeometry, most: number, order: number) {
    shape.translate(0, 0.5, 0);
    this.mesh = new InstancedMesh(shape, overlayMaterial(), most);
    this.mesh.frustumCulled = false;
    this.mesh.renderOrder = order;
    this.mesh.count = 0;
  }

  add(base: Vector3, turn: Quaternion, radius: number, length: number, color: Color): void {
    const { mesh } = this;
    this.#matrix.compose(base, turn, this.#scale.set(radius, length, radius));
    mesh.setMatrixAt(mesh.count, this.#matrix);
    mesh.setColorAt(mesh.count, color);
    mesh.count += 1;
  }

  finish(): void {
    this.mesh.instanceMatrix.needsUpdate = true;
    if (this.mesh.instanceColor !== null) {
      this.mesh.instanceColor.needsUpdate = true;
    }
  }

  dispose(): void {
    this.mesh.geometry.dispose();
    this.mesh.dispose();
  }
}

export class Arrows {
  readonly group = new Group();
  readonly #shafts: Pieces;
  readonly #heads: Pieces;
  readonly #edge: Color;
  readonly #turn = new Quaternion();
  readonly #direction = new Vector3();
  readonly #base = new Vector3();
  #spanM = 1;

  /** Room for `most` arrows, with edges of the color `edge`. */
  constructor(most: number, edge: Color) {
    this.#edge = edge;
    this.#shafts = new Pieces(new CylinderGeometry(1, 1, 1, SIDES), most * PARTS_EACH, 2);
    this.#heads = new Pieces(new ConeGeometry(1, 1, SIDES), most * PARTS_EACH, 3);
    this.group.add(this.#shafts.mesh, this.#heads.mesh);
  }

  /** Clears the picture before, for a vehicle of this span. */
  begin(spanM: number): void {
    this.#spanM = spanM;
    this.#shafts.mesh.count = 0;
    this.#heads.mesh.count = 0;
  }

  /** Draws `arrow`. Returns where it ends, or nothing if there is none to see. */
  add({ from, vector, color, heads }: Arrow): Vector3 | undefined {
    const length = vector.length();
    if (!(length >= LEAST_LENGTH * this.#spanM) || !Number.isFinite(length)) {
      return undefined;
    }
    this.#direction.copy(vector).divideScalar(length);
    this.#turn.setFromUnitVectors(UP, this.#direction);
    const whole = WHOLE_HEADS * HEAD_LENGTH * this.#spanM;
    const size = this.#spanM * Math.min(length / whole, 1);
    const head = HEAD_LENGTH * size;
    this.#shaft(from, length - head, size, color);
    for (let place = heads - 1; place >= 0; place -= 1) {
      this.#head(from, length - head * (1 + 0.6 * place), size, color);
    }
    return from.clone().add(vector);
  }

  finish(): void {
    this.#shafts.finish();
    this.#heads.finish();
  }

  dispose(): void {
    this.#shafts.dispose();
    this.#heads.dispose();
  }

  #at(from: Vector3, along: number): Vector3 {
    return this.#base.copy(from).addScaledVector(this.#direction, along);
  }

  #shaft(from: Vector3, length: number, size: number, color: Color): void {
    const [radius, edge] = [SHAFT_RADIUS * size, EDGE * size];
    const around = this.#at(from, -edge);
    this.#shafts.add(around, this.#turn, radius + edge, length + edge, this.#edge);
    this.#shafts.add(this.#at(from, 0), this.#turn, radius, length, color);
  }

  #head(from: Vector3, start: number, size: number, color: Color): void {
    const [radius, length, edge] = [HEAD_RADIUS * size, HEAD_LENGTH * size, EDGE * size];
    // Of a cone as slim as this, an edge as wide all around stands out this far at the point.
    const point = (edge * Math.hypot(radius, length)) / radius;
    const all = length + edge + point;
    const wide = (radius * all) / length;
    this.#heads.add(this.#at(from, start - edge), this.#turn, wide, all, this.#edge);
    this.#heads.add(this.#at(from, start), this.#turn, radius, length, color);
  }
}
