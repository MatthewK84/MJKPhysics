/** Many colored lines in one draw, over a dark edge (#68). */
import { Group, Line2NodeMaterial } from 'three/webgpu';
import type { Color, InterleavedBufferAttribute, Vector3 } from 'three/webgpu';
import { diffuseColor } from 'three/tsl';
import { LineSegments2 } from 'three/addons/lines/webgpu/LineSegments2.js';
import { LineSegmentsGeometry } from 'three/addons/lines/LineSegmentsGeometry.js';

/** Two ends of three numbers. */
const NUMBERS_EACH = 6;
const EDGE_PX = 1;

function lineOf(shape: LineSegmentsGeometry, widthPx: number, color?: Color): LineSegments2 {
  const material = new Line2NodeMaterial({ linewidth: widthPx });
  if (color === undefined) {
    material.vertexColors = true;
  } else {
    material.color.copy(color);
  }
  material.transparent = true;
  material.depthWrite = false;
  material.fog = false;
  // Its soft ends are half clear on lines this thin, and would show where every piece begins.
  material.alphaToCoverage = false;
  // A saturated color is less than no light of another primary, which three.js would make zero.
  material.outputNode = diffuseColor;
  const line = new LineSegments2(shape, material);
  line.frustumCulled = false;
  return line;
}

/** Lines that the scene hides where something stands before them. */
export class Lines {
  readonly group = new Group();
  readonly #places: Float32Array;
  readonly #colors: Float32Array;
  readonly #shape = new LineSegmentsGeometry();
  #count = 0;

  /** Room for `most` pieces, `widthPx` points wide, with an edge of the color `edge`. */
  constructor(most: number, widthPx: number, edge: Color) {
    this.#places = new Float32Array(most * NUMBERS_EACH);
    this.#colors = new Float32Array(most * NUMBERS_EACH);
    this.#shape.setPositions(this.#places);
    this.#shape.setColors(this.#colors);
    const around = lineOf(this.#shape, widthPx + 2 * EDGE_PX, edge);
    const line = lineOf(this.#shape, widthPx);
    around.renderOrder = 0;
    line.renderOrder = 1;
    this.group.add(around, line);
  }

  begin(): void {
    this.#count = 0;
  }

  /** Adds a piece from `from`, in `first`, to `to`, in `last`. */
  add(from: Vector3, to: Vector3, first: Color, last: Color = first): void {
    const start = this.#count * NUMBERS_EACH;
    from.toArray(this.#places, start);
    to.toArray(this.#places, start + 3);
    first.toArray(this.#colors, start);
    last.toArray(this.#colors, start + 3);
    this.#count += 1;
  }

  finish(): void {
    this.#shape.instanceCount = this.#count;
    this.group.visible = this.#count > 0;
    for (const name of ['instanceStart', 'instanceColorStart']) {
      const { data } = this.#shape.getAttribute(name) as InterleavedBufferAttribute;
      data.clearUpdateRanges();
      data.addUpdateRange(0, this.#count * NUMBERS_EACH);
      data.needsUpdate = true;
    }
  }

  dispose(): void {
    this.#shape.dispose();
  }
}
