/** Encodes the pictures of a film with the browser's own encoder (#70). It never drops one. */
import type { Chunk, FilmInfo } from './webm.ts';

/** In the order in which they are tried: what WebM may hold, and the browsers' names for them. */
const CODECS = [
  { codec: 'V_VP9', name: 'vp09.00.51.08' },
  { codec: 'V_VP8', name: 'vp8' },
] as const;

/** Bits for each point of each picture: enough for grass and rotors without blocks. */
const BITS = 0.12;
/** At least so often, a picture stands on its own, so that players can begin there. */
const KEY_EVERY_S = 2;
/** Pictures that wait for the encoder. More would only fill the memory. */
const MOST_WAITING = 4;
/** How often to look whether it has room again. */
const WAIT_MS = 5;

export interface PictureSize {
  readonly width: number;
  readonly height: number;
}

export interface Format extends PictureSize {
  readonly framesPerSecond: number;
}

interface Choice {
  readonly codec: FilmInfo['codec'];
  readonly config: VideoEncoderConfig;
}

/** The first codec that this browser encodes. */
async function chosen({ width, height, framesPerSecond }: Format): Promise<Choice> {
  if (typeof VideoEncoder === 'undefined') {
    throw new Error('This browser cannot encode a video.');
  }
  for (const { codec, name } of CODECS) {
    const config: VideoEncoderConfig = {
      codec: name,
      width,
      height,
      framerate: framesPerSecond,
      bitrate: Math.round(BITS * width * height * framesPerSecond),
      // An encoder in a hurry may leave pictures out. This one is not.
      latencyMode: 'quality',
    };
    const { supported } = await VideoEncoder.isConfigSupported(config);
    if (supported === true) {
      return { codec, config };
    }
  }
  throw new Error(`This browser cannot encode a video of ${String(width)} by ${String(height)}.`);
}

export class FilmEncoder {
  readonly codec: FilmInfo['codec'];
  readonly #encoder: VideoEncoder;
  readonly #framesPerSecond: number;
  readonly #canvas: HTMLCanvasElement;
  readonly #chunks: Chunk[] = [];
  #taken = 0;
  #failed: Error | undefined;

  private constructor(
    { codec, config }: Choice,
    framesPerSecond: number,
    canvas: HTMLCanvasElement,
  ) {
    this.codec = codec;
    this.#canvas = canvas;
    this.#framesPerSecond = framesPerSecond;
    this.#encoder = new VideoEncoder({
      output: (chunk): void => {
        const bytes = new Uint8Array(chunk.byteLength);
        chunk.copyTo(bytes);
        this.#chunks.push({ timeMs: chunk.timestamp / 1000, isKey: chunk.type === 'key', bytes });
      },
      error: (error): void => {
        this.#failed = error;
      },
    });
    this.#encoder.configure(config);
  }

  /** Gets ready for pictures of `canvas`, which has to have the size that `format` says. */
  static async start(format: Format, canvas: HTMLCanvasElement): Promise<FilmEncoder> {
    return new FilmEncoder(await chosen(format), format.framesPerSecond, canvas);
  }

  /** Takes what is on the canvas now as the next picture. Call it right after drawing. */
  take(): void {
    this.#check();
    const at = (index: number): number => Math.round((1e6 * index) / this.#framesPerSecond);
    const timestamp = at(this.#taken);
    const frame = new VideoFrame(this.#canvas, {
      timestamp,
      duration: at(this.#taken + 1) - timestamp,
    });
    const keyFrame = this.#taken % (KEY_EVERY_S * this.#framesPerSecond) === 0;
    this.#encoder.encode(frame, { keyFrame });
    frame.close();
    this.#taken += 1;
  }

  /** Waits until the encoder has room for another picture. */
  async ready(): Promise<void> {
    while (this.#encoder.encodeQueueSize > MOST_WAITING && this.#failed === undefined) {
      // Not until its next event, which an encoder that fails may never send.
      await new Promise((resolve) => {
        setTimeout(resolve, WAIT_MS);
      });
    }
    this.#check();
  }

  /** Every picture that was taken, encoded. Throws if one is missing. */
  async finish(): Promise<readonly Chunk[]> {
    await this.#encoder.flush();
    this.#check();
    this.#encoder.close();
    if (this.#chunks.length !== this.#taken) {
      const [there, taken] = [this.#chunks.length, this.#taken].map(String);
      throw new Error(`The encoder left out pictures: ${there ?? ''} of ${taken ?? ''} are there.`);
    }
    return this.#chunks;
  }

  /** Ends without a film. */
  drop(): void {
    if (this.#encoder.state !== 'closed') {
      this.#encoder.close();
    }
  }

  #check(): void {
    if (this.#failed !== undefined) {
      throw this.#failed;
    }
  }
}
