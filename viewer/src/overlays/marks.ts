/** Names and symbols in the scene, the same size on the screen wherever they are (#41). */
import {
  CanvasTexture,
  DynamicDrawUsage,
  InstancedBufferGeometry,
  InstancedInterleavedBuffer,
  InterleavedBufferAttribute,
  LinearFilter,
  Mesh,
  MeshBasicNodeMaterial,
  PlaneGeometry,
} from 'three/webgpu';
import type { Color, Node, UniformNode, Vector3 } from 'three/webgpu';
import {
  attribute,
  cameraProjectionMatrix,
  cameraViewMatrix,
  mix,
  positionGeometry,
  texture,
  uniform,
  uv,
  vec2,
  vec4,
} from 'three/tsl';

/** Points of the marks' own picture for each point of the page, so they are sharp on any screen. */
const SHARPNESS = 3;
const TEXT_PX = 11;
const PADDING_PX = 3;
/** From the end of an arrow to its name. */
const GAP_PX = 6;
const SYMBOL_PX = 15;
/** Between two marks in their picture. */
const APART_PX = 1;

/** The marks' two colors, as light in the scene. */
export interface Ink {
  readonly ink: Color;
  readonly paper: Color;
}

/** Which way from its place a mark is: past the end of an arrow is `beyond`. */
type Side = 'left' | 'right' | 'middle' | 'beyond';

/** Right and up on the screen, and 1 if the arrow says it instead. */
const SIDES: Readonly<Record<Side, readonly [number, number, number]>> = {
  left: [-1, 0, 0],
  right: [1, 0, 0],
  middle: [0, 0, 0],
  beyond: [0, 0, 1],
};

/** One name or symbol. */
export interface Mark {
  readonly widthPx: number;
  readonly heightPx: number;
  readonly side: Side;
  /** Draws it from the origin on: white will be ink, black paper, and the rest is not drawn. */
  readonly draw: (context: CanvasRenderingContext2D) => void;
}

/** What each mark shown has in the buffer, and how many numbers. */
const NUMBERS = { place: 3, along: 3, size: 2, side: 3, part: 4 } as const;
const EACH = Object.values(NUMBERS).reduce((sum, count) => sum + count, 0);

function canvasOf(widthPx: number, heightPx: number): CanvasRenderingContext2D {
  const canvas = document.createElement('canvas');
  canvas.width = Math.ceil(widthPx * SHARPNESS);
  canvas.height = Math.ceil(heightPx * SHARPNESS);
  const context = canvas.getContext('2d');
  if (context === null) {
    throw new Error('The browser cannot draw names for the overlays.');
  }
  context.scale(SHARPNESS, SHARPNESS);
  return context;
}

/** `text` on a small plate, in the page's monospaced letters. */
export function label(text: string, side: Side = 'beyond'): Mark {
  const family = getComputedStyle(document.documentElement).getPropertyValue('--font-mono');
  const font = `600 ${String(TEXT_PX)}px ${family}`;
  const measure = canvasOf(1, 1);
  measure.font = font;
  const widthPx = Math.ceil(measure.measureText(text).width) + 2 * PADDING_PX;
  const heightPx = TEXT_PX + 2 * PADDING_PX;
  const draw = (sheet: CanvasRenderingContext2D): void => {
    const context = sheet;
    context.fillStyle = 'black';
    context.fillRect(0, 0, widthPx, heightPx);
    context.fillStyle = 'white';
    context.font = font;
    context.textBaseline = 'middle';
    context.fillText(text, PADDING_PX, heightPx / 2 + 0.5);
  };
  return { widthPx, heightPx, side, draw };
}

/** A symbol on a disk of paper. `draw` is given its middle. */
function symbol(draw: (context: CanvasRenderingContext2D, middle: number) => void): Mark {
  const middle = SYMBOL_PX / 2;
  return {
    widthPx: SYMBOL_PX,
    heightPx: SYMBOL_PX,
    side: 'middle',
    draw: (sheet): void => {
      const context = sheet;
      context.fillStyle = 'black';
      context.beginPath();
      context.arc(middle, middle, middle, 0, 2 * Math.PI);
      context.fill();
      context.fillStyle = 'white';
      context.strokeStyle = 'white';
      draw(context, middle);
    },
  };
}

/** The usual sign for a center of mass: a disk in quarters. */
export function massSymbol(): Mark {
  return symbol((context, middle) => {
    context.beginPath();
    context.arc(middle, middle, middle - 1.5, 0, 2 * Math.PI);
    context.stroke();
    for (const start of [0, Math.PI]) {
      context.beginPath();
      context.moveTo(middle, middle);
      context.arc(middle, middle, middle - 1.5, start, start + Math.PI / 2);
      context.fill();
    }
  });
}

/** The usual sign for a center of pressure: a ring with a dot. */
export function pressureSymbol(): Mark {
  return symbol((context, middle) => {
    context.beginPath();
    context.arc(middle, middle, middle - 2, 0, 2 * Math.PI);
    context.stroke();
    context.beginPath();
    context.arc(middle, middle, 2, 0, 2 * Math.PI);
    context.fill();
  });
}

/** The part of the marks' picture that a mark has: its corner and its size, as shares. */
type Part = readonly [left: number, bottom: number, width: number, height: number];

/** Every mark in one picture, one below another. */
function sheetOf(marks: readonly Mark[]): {
  readonly drawn: CanvasTexture;
  readonly parts: ReadonlyMap<Mark, Part>;
} {
  const width = Math.max(...marks.map(({ widthPx }) => widthPx));
  const height = marks.reduce((sum, { heightPx }) => sum + heightPx + APART_PX, 0);
  const context = canvasOf(width, height);
  const parts = new Map<Mark, Part>();
  let top = 0;
  for (const mark of marks) {
    const { widthPx, heightPx } = mark;
    context.save();
    context.translate(0, top);
    mark.draw(context);
    context.restore();
    const bottom = 1 - (top + heightPx) / height;
    parts.set(mark, [0, bottom, widthPx / width, heightPx / height]);
    top += heightPx + APART_PX;
  }
  const drawn = new CanvasTexture(context.canvas);
  drawn.minFilter = LinearFilter;
  drawn.generateMipmaps = false;
  return { drawn, parts };
}

/**
 * Where a corner of a mark is in the picture. A mark beyond an arrow is moved along it, as the arrow
 * lies in the picture, until it is clear of its end. The camera of the very picture says which way
 * that is.
 */
function cornerOf(perPixel: Node<'float'>): Node<'vec4'> {
  const [size, side] = [attribute('size', 'vec2'), attribute('side', 'vec3')];
  const end = cameraViewMatrix.mul(vec4(attribute('place', 'vec3'), 1)).xyz;
  const away = end.z.negate();
  const way = cameraViewMatrix.mul(vec4(attribute('along', 'vec3'), 0)).xyz;
  // How the end of the arrow moves in the picture as the arrow grows. One that points at the camera
  // does not, and has its name on the right.
  const moves = way.xy.mul(away).add(end.xy.mul(way.z)).div(away);
  const beyond = moves.add(vec2(0.001, 0)).normalize();
  const toward = mix(side.xy, beyond, side.z);
  const middle = toward.mul(toward.abs().dot(size.mul(0.5)).add(GAP_PX));
  const corner = positionGeometry.xy.mul(size).add(middle).mul(perPixel).mul(away);
  return cameraProjectionMatrix.mul(vec4(end.xy.add(corner), end.z, 1));
}

/** What `drawn` has, in the colors of `ink`, facing the camera. */
function materialOf(
  drawn: CanvasTexture,
  { ink, paper }: Ink,
  perPixel: Node<'float'>,
): MeshBasicNodeMaterial {
  const material = new MeshBasicNodeMaterial({ depthTest: false, depthWrite: false });
  material.transparent = true;
  material.fog = false;
  const part = attribute('part', 'vec4');
  const mask = texture(drawn, part.xy.add(uv().mul(part.zw)));
  material.colorNode = mix(uniform(paper), uniform(ink), mask.r);
  material.opacityNode = mask.a;
  material.vertexNode = cornerOf(perPixel);
  return material;
}

/** A plate for each mark, all of them in one draw. */
function platesOf(numbers: InstancedInterleavedBuffer): InstancedBufferGeometry {
  const plates = new InstancedBufferGeometry();
  const plate = new PlaneGeometry(1, 1);
  plates.setIndex(plate.getIndex());
  for (const name of ['position', 'uv']) {
    plates.setAttribute(name, plate.getAttribute(name));
  }
  let offset = 0;
  for (const [name, count] of Object.entries(NUMBERS)) {
    plates.setAttribute(name, new InterleavedBufferAttribute(numbers, count, offset));
    offset += count;
  }
  return plates;
}

/** The marks of a picture. */
export class Marks {
  readonly mesh: Mesh<InstancedBufferGeometry, MeshBasicNodeMaterial>;
  readonly #drawn: CanvasTexture;
  readonly #parts: ReadonlyMap<Mark, Part>;
  readonly #numbers: InstancedInterleavedBuffer;
  readonly #perPixel: UniformNode<'float', number> = uniform(0);
  #shown = 0;

  /** For pictures of `marks`, each at most once. */
  constructor(marks: readonly Mark[], ink: Ink) {
    const { drawn, parts } = sheetOf(marks);
    this.#drawn = drawn;
    this.#parts = parts;
    this.#numbers = new InstancedInterleavedBuffer(new Float32Array(marks.length * EACH), EACH);
    this.#numbers.setUsage(DynamicDrawUsage);
    this.mesh = new Mesh(platesOf(this.#numbers), materialOf(drawn, ink, this.#perPixel));
    this.mesh.renderOrder = 4;
    this.mesh.frustumCulled = false;
    this.begin(0);
    this.finish();
  }

  /** Clears the picture before. A point of the page is `perPixel` high 1 m from the camera. */
  begin(perPixel: number): void {
    this.#perPixel.value = perPixel;
    this.#shown = 0;
  }

  /** Puts `mark` at `place`, where the arrow `along` ends if it is beyond one. */
  add(mark: Mark, place: Vector3, along?: Vector3): void {
    const part = this.#parts.get(mark);
    if (part === undefined) {
      throw new Error('a mark that is not in the picture of marks');
    }
    const { x = 0, y = 0, z = 0 } = along ?? {};
    const long = Math.hypot(x, y, z) || 1;
    const numbers = [
      ...[place.x, place.y, place.z],
      ...[x / long, y / long, z / long],
      ...[mark.widthPx, mark.heightPx],
      ...SIDES[mark.side],
      ...part,
    ];
    this.#numbers.array.set(numbers, this.#shown * EACH);
    this.#shown += 1;
  }

  finish(): void {
    this.mesh.visible = this.#shown > 0;
    this.mesh.geometry.instanceCount = this.#shown;
    this.#numbers.needsUpdate = true;
  }

  dispose(): void {
    this.#drawn.dispose();
    this.mesh.geometry.dispose();
    this.mesh.material.dispose();
  }
}
