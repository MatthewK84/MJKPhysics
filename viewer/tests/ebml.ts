/** Reads the elements of a WebM file (RFC 8794), to check the ones that the viewer writes. */

export interface Element {
  readonly id: number;
  /** Where its identifier, its contents and the next element begin, in bytes. */
  readonly at: number;
  readonly from: number;
  readonly to: number;
  readonly body: Uint8Array;
}

/** A number of `size` bytes at `at`, without the length's first bit if `isLength`. */
function read(bytes: Uint8Array, at: number, isLength: boolean): readonly [number, number] {
  const first = bytes[at] ?? 0;
  const size = Math.clz32(first) - 23;
  const own = isLength ? first % 2 ** (8 - size) : first;
  const rest = bytes.subarray(at + 1, at + size);
  return [rest.reduce((sum, byte) => 256 * sum + byte, own), size];
}

/** The elements between `from` and the end, one after the other. */
export function elements(bytes: Uint8Array, from = 0): readonly Element[] {
  const found: Element[] = [];
  let at = from;
  while (at < bytes.length) {
    const [id, idSize] = read(bytes, at, false);
    const [length, lengthSize] = read(bytes, at + idSize, true);
    const start = at + idSize + lengthSize;
    const to = start + length;
    found.push({ id, at, from: start, to, body: bytes.subarray(start, to) });
    at = to;
  }
  return found;
}

/** The contents of the elements that `path` leads to. */
export function inside(bytes: Uint8Array, path: readonly number[]): readonly Uint8Array[] {
  let bodies = [bytes];
  for (const id of path) {
    bodies = bodies.flatMap((body) =>
      elements(body)
        .filter((element) => element.id === id)
        .map((element) => element.body),
    );
  }
  return bodies;
}

export function whole(bytes: Uint8Array): number {
  return bytes.reduce((sum, byte) => 256 * sum + byte, 0);
}

const SEGMENT = 0x18538067;
const CLUSTER = 0x1f43b675;
const TIMESTAMP = 0xe7;
const BLOCK = 0xa3;

/** When each picture is shown, in milliseconds. */
export function pictureTimes(file: Uint8Array): readonly number[] {
  return inside(file, [SEGMENT, CLUSTER]).flatMap((cluster) => {
    const [start] = inside(cluster, [TIMESTAMP]);
    const fromMs = whole(start ?? new Uint8Array());
    return inside(cluster, [BLOCK]).map((block) => fromMs + whole(block.subarray(1, 3)));
  });
}

/** What the file says of the flight. */
export function tagsOf(file: Uint8Array): Readonly<Record<string, string>> {
  const text = new TextDecoder();
  const tags = inside(file, [SEGMENT, 0x1254c367, 0x7373, 0x67c8]);
  const pairs = tags.map((tag) => {
    const [name = '', value = ''] = [0x45a3, 0x4487].map((id) => text.decode(inside(tag, [id])[0]));
    return [name, value] as const;
  });
  return Object.fromEntries<string>(pairs);
}
