/** The browser's audio thread fills its blocks from here (#69). */
import { Mix } from './mix.ts';
import type { Moment } from './mix.ts';

/** What the audio thread has and TypeScript's own library does not know. */
declare const sampleRate: number;
declare function registerProcessor(name: string, processor: new () => Processor): void;
declare class AudioWorkletProcessor {
  readonly port: MessagePort;
}
interface Processor {
  process: (inputs: Float32Array[][], outputs: Float32Array[][]) => boolean;
}

class Rotors extends AudioWorkletProcessor implements Processor {
  readonly #mix = new Mix(sampleRate);

  constructor() {
    super();
    this.port.onmessage = ({ data }: MessageEvent<Moment>): void => {
      this.#mix.toward(data);
    };
  }

  process(_: Float32Array[][], [output = []]: Float32Array[][]): boolean {
    const [first, ...others] = output;
    if (first !== undefined) {
      for (let index = 0; index < first.length; index += 1) {
        first[index] = this.#mix.next();
      }
      for (const other of others) {
        other.set(first);
      }
    }
    return true;
  }
}

registerProcessor('rotors', Rotors);
