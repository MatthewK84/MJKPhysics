/** Asks the graphics card how long each drawing pass took (#71). */
import { InspectorBase, TimestampQuery } from 'three/webgpu';
import type { Object3D, WebGPURenderer } from 'three/webgpu';

import { PassTimes, partOf } from './pass-times.ts';
import type { PassTime } from './pass-times.ts';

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
  readonly #times = new PassTimes();
  /** The part of the picture of each pass without a time yet, by three.js's name for the pass. */
  readonly #waiting = new Map<string, string>();
  #isReading = false;

  private constructor(renderer: WebGPURenderer, backend: TimedBackend) {
    super();
    this.#renderer = renderer;
    this.#backend = backend;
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
        // The graphics card is lost, which the picture itself reports: there is no time to show.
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
    for (const kind of KINDS) {
      await this.#renderer.resolveTimestampsAsync(kind);
    }
    const pictures = new Set<string>();
    for (const [pass, part] of this.#waiting) {
      if (this.#backend.hasTimestampQuery(pass)) {
        this.#times.add(part, this.#backend.getTimestamp(pass));
        // A pass's name ends with the number of its picture.
        pictures.add(pass.slice(pass.lastIndexOf(':')));
        this.#waiting.delete(pass);
      }
    }
    this.#times.count(pictures.size);
  }
}
