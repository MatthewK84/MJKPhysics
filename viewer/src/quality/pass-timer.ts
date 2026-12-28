/** Asks the graphics card how long each drawing pass took (#71). */
import { InspectorBase, TimestampQuery } from 'three/webgpu';
import type { Object3D, WebGPURenderer } from 'three/webgpu';

import { SpanReader } from './pass-spans.ts';
import { BusyTime, PassTimes, partOf } from './pass-times.ts';
import type { PassShare, PassTime } from './pass-times.ts';

const KINDS = [TimestampQuery.RENDER, TimestampQuery.COMPUTE] as const;
/** Passes that wait for their time, at most. More means that no times come. */
const MOST_WAITING = 1000;

/** What three.js's graphics interfaces have for timing, which its type declarations leave out. */
interface TimedBackend {
  readonly trackTimestamp: boolean;
  readonly hasTimestamp: boolean;
  readonly hasTimestampQuery: (pass: string) => boolean;
  readonly getTimestamp: (pass: string) => number;
}

function isTimed(backend: object): backend is TimedBackend {
  return (
    'trackTimestamp' in backend &&
    'hasTimestamp' in backend &&
    'hasTimestampQuery' in backend &&
    'getTimestamp' in backend
  );
}

/** Listens to every pass that three.js draws, and reads their times as they arrive. */
export class PassTimer extends InspectorBase {
  readonly #renderer: WebGPURenderer;
  readonly #backend: TimedBackend;
  /** None with WebGL2, where no two passes are timed at once. */
  readonly #spans: SpanReader | undefined;
  readonly #busy = new BusyTime();
  readonly #times = new PassTimes();
  /** The part of the picture of each pass without a time yet, by three.js's name for the pass. */
  readonly #waiting = new Map<string, string>();
  #isReading = false;

  private constructor(renderer: WebGPURenderer, backend: TimedBackend) {
    super();
    this.#renderer = renderer;
    this.#backend = backend;
    this.#spans = SpanReader.of(backend);
  }

  /** Begins to time `renderer`, which must have been made to; none if the browser can't. */
  static attach(renderer: WebGPURenderer): PassTimer | undefined {
    const { backend } = renderer;
    if (!isTimed(backend) || !backend.trackTimestamp || !backend.hasTimestamp) {
      return undefined;
    }
    const timer = new PassTimer(renderer, backend);
    Object.assign(renderer, { inspector: timer });
    return timer;
  }

  /** What each part of a picture took, on average, since the last call. */
  take(): readonly PassTime[] {
    return this.#times.take();
  }

  override beginRender(pass: string, scene: Object3D): void {
    this.#expect(pass, partOf(scene.name));
  }

  override beginCompute(pass: string, { name }: { readonly name: string }): void {
    this.#expect(pass, partOf(name === '' ? 'Compute' : name));
  }

  /** After each picture. The answer takes a few pictures to arrive, and nothing waits for it. */
  override finish(): void {
    if (this.#isReading) {
      return;
    }
    this.#isReading = true;
    this.#read()
      .catch(() => {
        // The graphics card is lost, which the page reports: there is no time to show.
        this.#waiting.clear();
      })
      .finally(() => {
        this.#isReading = false;
      });
  }

  #expect(pass: string, part: string): void {
    if (this.#waiting.size >= MOST_WAITING) {
      this.#waiting.clear();
    }
    this.#waiting.set(pass, part);
  }

  async #read(): Promise<void> {
    const shares = await (this.#spans === undefined ? this.#taken() : this.#shared(this.#spans));
    const pictures = new Set<string>();
    for (const { pass, gpuMs } of shares) {
      const part = this.#waiting.get(pass);
      if (part !== undefined) {
        this.#times.add(part, gpuMs);
        // A pass's name ends with the number of its picture.
        pictures.add(pass.slice(pass.lastIndexOf(':')));
        this.#waiting.delete(pass);
      }
    }
    this.#times.count(pictures.size);
  }

  /** What passes took that the graphics card worked on at once. */
  async #shared(reader: SpanReader): Promise<readonly PassShare[]> {
    const spans = await Promise.all(
      KINDS.map(async (kind) =>
        reader.read(kind, async () => this.#renderer.resolveTimestampsAsync(kind)),
      ),
    );
    return this.#busy.share(spans.flat());
  }

  /** What passes took that were timed one after another. */
  async #taken(): Promise<readonly PassShare[]> {
    for (const kind of KINDS) {
      await this.#renderer.resolveTimestampsAsync(kind);
    }
    return Array.from(this.#waiting.keys())
      .filter((pass) => this.#backend.hasTimestampQuery(pass))
      .map((pass) => ({ pass, gpuMs: this.#backend.getTimestamp(pass) }));
  }
}
