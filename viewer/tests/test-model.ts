/**
 * A small glTF model made for the tests (#36): a square plate and an arrowhead ahead of it.
 *
 * glTF's axes: up is +Y, the front is +Z, and so left is +X. Lengths are in meters.
 */

const ARRAY_BUFFER = 34_962;
const FLOAT = 5126;
const TRIANGLES = 4;
const JSON_CHUNK = 0x4e4f534a;
const BINARY_CHUNK = 0x004e4942;
const MAGIC = 0x46546c67;

/** Seen from above: from the back left, counterclockwise. */
const PLATE = [
  [0.05, 0, -0.05],
  [0.05, 0, 0.05],
  [-0.05, 0, 0.05],
  [0.05, 0, -0.05],
  [-0.05, 0, 0.05],
  [-0.05, 0, -0.05],
] as const;
/** Its tip is 0.2 m ahead, 0.03 m to the right and 0.01 m up. */
const ARROW = [
  [0.03, 0, 0.1],
  [-0.03, 0.01, 0.2],
  [-0.03, 0, 0.1],
] as const;

/** One red point, as a PNG. */
const RED =
  'iVBORw0KGgoAAAANSUhEUgAAAAEAAAABCAYAAAAfFcSJAAAADUlEQVR4nGP4z8DwHwAFAAH/iZk9HQAAAABJRU5ErkJggg==';

export interface TestModel {
  /** Whether the plate has a picture on it. */
  readonly picture?: boolean;
  /** The address of a picture outside the file. */
  readonly pictureUrl?: string;
  /** The address of its corners, if they are outside the file. */
  readonly bufferUrl?: string;
  /** Whether it has a lamp and a camera. */
  readonly studio?: boolean;
  /** How many times the arrowhead is in it. */
  readonly arrows?: number;
}

type Corner = readonly [number, number, number];

/** A chunk of a `.glb` file: its length, its kind and its bytes, filled up to a multiple of four. */
function chunk(kind: number, bytes: Uint8Array, filler: number): Uint8Array<ArrayBuffer> {
  const length = Math.ceil(bytes.length / 4) * 4;
  const whole = new Uint8Array(8 + length).fill(filler);
  whole.set(new Uint8Array(new Uint32Array([length, kind]).buffer));
  whole.set(bytes, 8);
  return whole;
}

/** The least or greatest place along each axis, as `pick` says. */
function extreme(corners: readonly Corner[], pick: (...values: number[]) => number): number[] {
  return [0, 1, 2].map((axis) => Math.fround(pick(...corners.map((corner) => corner[axis] ?? 0))));
}

function accessor(corners: readonly Corner[], byteOffset: number): object {
  return {
    bufferView: 0,
    byteOffset,
    componentType: FLOAT,
    count: corners.length,
    type: 'VEC3',
    min: extreme(corners, Math.min),
    max: extreme(corners, Math.max),
  };
}

function primitive(position: number, material: number): object {
  // Every place on a picture of one point is that point.
  return { attributes: { POSITION: position, TEXCOORD_0: 2 }, material, mode: TRIANGLES };
}

/** Places on the plate's picture: its corners' first two numbers. */
const PICTURE_PLACES = {
  bufferView: 0,
  componentType: FLOAT,
  count: PLATE.length,
  type: 'VEC2',
};

/** A lamp and a camera, as many modeling programs add. */
const STUDIO = {
  nodes: [{ mesh: 0 }, { extensions: { KHR_lights_punctual: { light: 0 } } }, { camera: 0 }],
  scenes: [{ nodes: [0, 1, 2] }],
  cameras: [{ type: 'perspective', perspective: { yfov: 1, znear: 0.1 } }],
  extensionsUsed: ['KHR_lights_punctual'],
  extensions: { KHR_lights_punctual: { lights: [{ type: 'point', intensity: 1000 }] } },
};

function description(contents: TestModel): object {
  const { picture = false, pictureUrl, bufferUrl, arrows = 1, studio = false } = contents;
  const uri = pictureUrl ?? (picture ? `data:image/png;base64,${RED}` : undefined);
  const plate = uri === undefined ? {} : { baseColorTexture: { index: 0 } };
  return {
    asset: { version: '2.0', generator: 'MJKPhysics tests' },
    scene: 0,
    scenes: [{ nodes: [0] }],
    nodes: [{ mesh: 0 }],
    meshes: [
      {
        primitives: [primitive(0, 0), ...Array.from({ length: arrows }, () => primitive(1, 1))],
      },
    ],
    materials: [
      { doubleSided: true, pbrMetallicRoughness: plate },
      { doubleSided: true, pbrMetallicRoughness: { baseColorFactor: [1, 0.5, 0, 1] } },
    ],
    ...(uri === undefined ? {} : { images: [{ uri }], textures: [{ source: 0 }] }),
    accessors: [accessor(PLATE, 0), accessor(ARROW, PLATE.length * 12), PICTURE_PLACES],
    bufferViews: [
      {
        buffer: 0,
        byteLength: (PLATE.length + ARROW.length) * 12,
        byteStride: 12,
        target: ARRAY_BUFFER,
      },
    ],
    buffers: [
      {
        byteLength: (PLATE.length + ARROW.length) * 12,
        ...(bufferUrl === undefined ? {} : { uri: bufferUrl }),
      },
    ],
    ...(studio ? STUDIO : {}),
  };
}

/** The model's `.glb` file. */
export function testModel(contents: TestModel = {}): Uint8Array<ArrayBuffer> {
  const corners = new Uint8Array(new Float32Array([...PLATE, ...ARROW].flat()).buffer);
  const text = new TextEncoder().encode(JSON.stringify(description(contents)));
  const chunks = [chunk(JSON_CHUNK, text, 0x20), chunk(BINARY_CHUNK, corners, 0)];
  const length = chunks.reduce((sum, { length: bytes }) => sum + bytes, 12);
  const file = new Uint8Array(length);
  file.set(new Uint8Array(new Uint32Array([MAGIC, 2, length]).buffer));
  file.set(chunks[0] ?? [], 12);
  file.set(chunks[1] ?? [], 12 + (chunks[0]?.length ?? 0));
  return file;
}
