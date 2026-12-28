/**
 * Puts encoded pictures into a WebM file (#70), so that a film needs no library.
 *
 * WebM is a tree of elements, each with an identifier, a length and its contents: RFC 8794 has the coding, and
 * RFC 9559 the elements. A file is written once all of it is there, so every length is known.
 */

/** One encoded picture. */
export interface Chunk {
  readonly timeMs: number;
  /** Whether it can be shown without the ones before. */
  readonly isKey: boolean;
  readonly bytes: Uint8Array<ArrayBuffer>;
}

/** What a player has to know of a film. */
export interface FilmInfo {
  readonly codec: 'V_VP9' | 'V_VP8';
  readonly width: number;
  readonly height: number;
  readonly framesPerSecond: number;
  readonly durationMs: number;
  /** Names and texts that go along, such as the flight's fingerprint. */
  readonly tags: Readonly<Record<string, string>>;
}

type Bytes = Uint8Array<ArrayBuffer>;
type Part = Bytes | readonly Bytes[];

/** Elements by their identifiers, which have their own length in their first bits. */
const ID = {
  header: 0x1a45dfa3,
  version: 0x4286,
  readVersion: 0x42f7,
  maxIdLength: 0x42f2,
  maxSizeLength: 0x42f3,
  docType: 0x4282,
  docTypeVersion: 0x4287,
  docTypeReadVersion: 0x4285,
  segment: 0x18538067,
  seekHead: 0x114d9b74,
  seek: 0x4dbb,
  seekId: 0x53ab,
  seekPosition: 0x53ac,
  info: 0x1549a966,
  timestampScale: 0x2ad7b1,
  duration: 0x4489,
  muxer: 0x4d80,
  writer: 0x5741,
  tracks: 0x1654ae6b,
  track: 0xae,
  trackNumber: 0xd7,
  trackUid: 0x73c5,
  trackType: 0x83,
  lacing: 0x9c,
  codec: 0x86,
  frameDuration: 0x23e383,
  video: 0xe0,
  pixelWidth: 0xb0,
  pixelHeight: 0xba,
  tags: 0x1254c367,
  tag: 0x7373,
  targets: 0x63c0,
  simpleTag: 0x67c8,
  tagName: 0x45a3,
  tagString: 0x4487,
  cluster: 0x1f43b675,
  timestamp: 0xe7,
  simpleBlock: 0xa3,
  cues: 0x1c53bb6b,
  cuePoint: 0xbb,
  cueTime: 0xb3,
  cuePlace: 0xb7,
  cueTrack: 0xf7,
  cueCluster: 0xf1,
} as const;

/** The only track. */
const TRACK = 1;
const NANOSECONDS_IN_MS = 1_000_000;
/** The time of a picture is counted from its cluster's in 16 bits. */
const LONGEST_CLUSTER_MS = 30_000;
/** Lengths and places are written in full, so that they take the same room whatever they are. */
const LENGTH_BYTES = 8;

/** `value` in `size` bytes, the greatest first. */
function digits(value: number, size: number): Bytes {
  const bytes = new Uint8Array(size);
  let left = value;
  for (let at = size - 1; at >= 0; at -= 1) {
    bytes.set([left % 256], at);
    left = Math.floor(left / 256);
  }
  return bytes;
}

function joined(parts: readonly Bytes[]): Bytes {
  const bytes = new Uint8Array(parts.reduce((sum, { length }) => sum + length, 0));
  let at = 0;
  for (const part of parts) {
    bytes.set(part, at);
    at += part.length;
  }
  return bytes;
}

function idBytes(id: number): Bytes {
  const size = [0xff, 0xffff, 0xffffff].findIndex((most) => id <= most) + 1;
  return digits(id, size === 0 ? 4 : size);
}

/** An element's identifier and its length. */
function opening(id: number, length: number): Bytes {
  const size = digits(length, LENGTH_BYTES);
  // The first bit says that there are eight bytes.
  size.set([0x01]);
  return joined([idBytes(id), size]);
}

function element(id: number, contents: Part): Bytes {
  const body = contents instanceof Uint8Array ? contents : joined(contents);
  return joined([opening(id, body.length), body]);
}

function whole(id: number, value: number): Bytes {
  return element(id, digits(value, LENGTH_BYTES));
}

function text(id: number, value: string): Bytes {
  return element(id, new TextEncoder().encode(value));
}

function real(id: number, value: number): Bytes {
  const bytes = new Uint8Array(8);
  new DataView(bytes.buffer).setFloat64(0, value);
  return element(id, bytes);
}

function header(): Bytes {
  return element(ID.header, [
    whole(ID.version, 1),
    whole(ID.readVersion, 1),
    whole(ID.maxIdLength, 4),
    whole(ID.maxSizeLength, LENGTH_BYTES),
    text(ID.docType, 'webm'),
    whole(ID.docTypeVersion, 4),
    whole(ID.docTypeReadVersion, 2),
  ]);
}

/** What is known before the first picture. */
function description(info: FilmInfo): readonly Bytes[] {
  const { codec, width, height, framesPerSecond, durationMs, tags } = info;
  const about = element(ID.info, [
    whole(ID.timestampScale, NANOSECONDS_IN_MS),
    real(ID.duration, durationMs),
    text(ID.muxer, 'MJKPhysics'),
    text(ID.writer, 'MJKPhysics'),
  ]);
  const track = element(ID.track, [
    whole(ID.trackNumber, TRACK),
    whole(ID.trackUid, TRACK),
    whole(ID.trackType, 1),
    whole(ID.lacing, 0),
    text(ID.codec, codec),
    whole(ID.frameDuration, Math.round((1000 * NANOSECONDS_IN_MS) / framesPerSecond)),
    element(ID.video, [whole(ID.pixelWidth, width), whole(ID.pixelHeight, height)]),
  ]);
  const named = Object.entries(tags).map(([name, value]) =>
    element(ID.simpleTag, [text(ID.tagName, name), text(ID.tagString, value)]),
  );
  const tag = element(ID.tag, [element(ID.targets, []), ...named]);
  return [about, element(ID.tracks, track), element(ID.tags, tag)];
}

/** One encoded picture, in the cluster that begins at `startMs`. */
function block({ timeMs, isKey, bytes }: Chunk, startMs: number): Bytes {
  const after = digits(Math.round(timeMs) - startMs, 2);
  // The track's number with its length, the time, and whether the picture stands on its own.
  const lead = joined([digits(0x80 + TRACK, 1), after, digits(isKey ? 0x80 : 0, 1)]);
  return joined([opening(ID.simpleBlock, lead.length + bytes.length), lead, bytes]);
}

/** The pictures from each that stands on its own to the next one. */
function groups(chunks: readonly Chunk[]): readonly (readonly Chunk[])[] {
  const found: Chunk[][] = [];
  for (const chunk of chunks) {
    const last = found.at(-1);
    if (last === undefined || chunk.isKey) {
      found.push([chunk]);
    } else {
      last.push(chunk);
    }
  }
  return found;
}

interface Cluster {
  readonly startMs: number;
  readonly bytes: Bytes;
}

function clusterOf(chunks: readonly Chunk[]): Cluster {
  const startMs = Math.round(chunks[0]?.timeMs ?? 0);
  const lastMs = chunks.at(-1)?.timeMs ?? 0;
  if (lastMs - startMs > LONGEST_CLUSTER_MS) {
    throw new RangeError('a film needs a picture that stands on its own more often');
  }
  const blocks = chunks.map((chunk) => block(chunk, startMs));
  return { startMs, bytes: element(ID.cluster, [whole(ID.timestamp, startMs), ...blocks]) };
}

/** Where to look for each cluster, so that a player can go to any moment. `at` is where the first is. */
function cuesOf(clusters: readonly Cluster[], at: number): Bytes {
  let place = at;
  const points = clusters.map(({ startMs, bytes }) => {
    const where = element(ID.cuePlace, [whole(ID.cueTrack, TRACK), whole(ID.cueCluster, place)]);
    place += bytes.length;
    return element(ID.cuePoint, [whole(ID.cueTime, startMs), where]);
  });
  return element(ID.cues, points);
}

/** Says where the list of clusters is, `at` bytes into the segment. */
function seekHead(at: number): Bytes {
  const seek = [element(ID.seekId, idBytes(ID.cues)), whole(ID.seekPosition, at)];
  return element(ID.seekHead, element(ID.seek, seek));
}

/** A film of `chunks`, in the order of their times. The first has to stand on its own. */
export function webm(info: FilmInfo, chunks: readonly Chunk[]): Blob {
  if (chunks[0]?.isKey !== true) {
    throw new RangeError('a film begins with a picture that stands on its own');
  }
  const known = joined(description(info));
  const clusters = groups(chunks).map(clusterOf);
  const from = seekHead(0).length + known.length;
  const total = clusters.reduce((sum, { bytes }) => sum + bytes.length, 0);
  const cues = cuesOf(clusters, from);
  const segment = [seekHead(from + total), known, ...clusters.map(({ bytes }) => bytes), cues];
  const length = from + total + cues.length;
  return new Blob([header(), opening(ID.segment, length), ...segment], { type: 'video/webm' });
}
