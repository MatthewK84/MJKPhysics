/**
 * Reads when the graphics card began and ended each drawing pass with WebGPU (#71).
 *
 * three.js only tells how long each pass took. That can't be added up: many graphics cards work on several passes
 * at once, and the wait of one for another is in the time of both. So this reads the moments themselves, from the
 * buffer that three.js has just had them written to. It changes nothing that belongs to three.js.
 */

/** From when to when the graphics card worked on a pass, in milliseconds of its own clock. */
export interface PassSpan {
  /** three.js's name for the pass. */
  readonly pass: string;
  readonly startMs: number;
  readonly endMs: number;
}

/** The parts of WebGPU that this needs, which the type declarations of the page leave out. */
interface MappedBuffer {
  readonly mapAsync: (mode: number, offset: number, size: number) => Promise<unknown>;
  readonly getMappedRange: (offset: number, size: number) => ArrayBuffer;
  readonly unmap: () => void;
}

interface Encoder {
  readonly copyBufferToBuffer: (
    from: object,
    fromOffset: number,
    to: object,
    toOffset: number,
    size: number,
  ) => void;
  readonly finish: () => object;
}

interface Device {
  readonly createBuffer: (wanted: { size: number; usage: number }) => MappedBuffer;
  readonly createCommandEncoder: () => Encoder;
  readonly queue: { readonly submit: (commands: readonly object[]) => void };
}

/** What three.js keeps for the passes of one kind. */
interface Pool {
  /** Where the start of each pass is among the moments; its end is the next. Empty once they were asked for. */
  readonly queryOffsets: ReadonlyMap<string, number>;
  /** Where the graphics card writes the moments when they are asked for. */
  readonly resolveBuffer: object;
}

/** three.js's graphics interface, if it is WebGPU's. */
interface Backend {
  readonly device: Device;
  readonly timestampQueryPool: Readonly<Record<string, unknown>>;
}

/** WebGPU's numbers for a buffer that is copied to and read, and for reading it. */
const COPY_DST_AND_MAP_READ = 0x0008 | 0x0001;
const READ = 0x0001;

/** As many as three.js asks for at once, at most. */
const MOST_MOMENTS = 2048;
const BYTES_EACH = BigUint64Array.BYTES_PER_ELEMENT;
const NS_PER_MS = 1e6;

function isBackend(backend: object): backend is Backend {
  return (
    'isWebGPUBackend' in backend &&
    'device' in backend &&
    'timestampQueryPool' in backend &&
    typeof backend.timestampQueryPool === 'object'
  );
}

function isPool(pool: unknown): pool is Pool {
  return (
    typeof pool === 'object' &&
    pool !== null &&
    'queryOffsets' in pool &&
    pool.queryOffsets instanceof Map &&
    'resolveBuffer' in pool &&
    typeof pool.resolveBuffer === 'object'
  );
}

/** The spans of the passes whose moments are in `moments`, in nanoseconds, from where `offsets` says. */
export function spansOf(
  offsets: ReadonlyMap<string, number>,
  moments: BigUint64Array,
): readonly PassSpan[] {
  return Array.from(offsets, ([pass, offset]) => {
    const [start = 0n, end = 0n] = moments.subarray(offset, offset + 2);
    return { pass, startMs: Number(start) / NS_PER_MS, endMs: Number(end) / NS_PER_MS };
  });
}

export class SpanReader {
  readonly #backend: Backend;
  /** One for each kind of pass, as large as three.js's. */
  readonly #buffers = new Map<string, MappedBuffer>();

  private constructor(backend: Backend) {
    this.#backend = backend;
  }

  /** What reads the moments of three.js's `backend`; none for WebGL2, which times one pass after another. */
  static of(backend: object): SpanReader | undefined {
    return isBackend(backend) ? new SpanReader(backend) : undefined;
  }

  /**
   * The passes of a `kind` since the last call. `ask` has three.js ask for their moments, which has to be over by
   * the time it returns its promise.
   */
  async read(kind: string, ask: () => Promise<unknown>): Promise<readonly PassSpan[]> {
    const pool = this.#backend.timestampQueryPool[kind];
    if (!isPool(pool)) {
      return [];
    }
    const offsets = new Map(pool.queryOffsets);
    const asked = ask();
    const isAsked = offsets.size > 0 && pool.queryOffsets.size === 0;
    const spans = isAsked ? await this.#copied(kind, pool.resolveBuffer, offsets) : [];
    await asked;
    return spans;
  }

  async #copied(
    kind: string,
    from: object,
    offsets: ReadonlyMap<string, number>,
  ): Promise<readonly PassSpan[]> {
    const { device } = this.#backend;
    const size = BYTES_EACH * (Math.max(...offsets.values()) + 2);
    const buffer = this.#bufferFor(kind);
    const encoder = device.createCommandEncoder();
    encoder.copyBufferToBuffer(from, 0, buffer, 0, size);
    device.queue.submit([encoder.finish()]);
    await buffer.mapAsync(READ, 0, size);
    const spans = spansOf(offsets, new BigUint64Array(buffer.getMappedRange(0, size)));
    buffer.unmap();
    return spans;
  }

  #bufferFor(kind: string): MappedBuffer {
    const known = this.#buffers.get(kind);
    if (known !== undefined) {
      return known;
    }
    const wanted = { size: BYTES_EACH * MOST_MOMENTS, usage: COPY_DST_AND_MAP_READ };
    const buffer = this.#backend.device.createBuffer(wanted);
    this.#buffers.set(kind, buffer);
    return buffer;
  }
}
