/** All of an aircraft's rotors at the listener's ear (#69). */
import { Voice } from './voice.ts';
import type { Rotor } from './voice.ts';

/** What the page tells the sound, once for each picture. */
export interface Moment {
  readonly rotors: readonly Rotor[];
  /** What a pressure of 1 Pa becomes: 1 is as loud as the computer can. */
  readonly gain: number;
}

/** The sound of a moment is reached in at least this time, and in at most that. */
const SHORTEST_S = 1 / 120;
const LONGEST_S = 0.1;

export class Mix {
  readonly #rate: number;
  /** The gain reaches 95% of the next in 20 ms, so that nothing clicks. */
  readonly #pull: number;
  #voices: readonly Voice[] = [];
  #gain = 0;
  #aim = 0;
  /** Samples since the last moment. */
  #since = 0;

  /** For `rate` samples in a second. */
  constructor(rate: number) {
    this.#rate = rate;
    this.#pull = 3 / (0.02 * rate);
  }

  /** Goes on to `moment`, as fast as moments come. */
  toward({ rotors, gain }: Moment): void {
    const [least, most] = [SHORTEST_S, LONGEST_S].map((s) => Math.round(s * this.#rate));
    const samples = Math.min(Math.max(this.#since, least ?? 1), most ?? 1);
    this.#since = 0;
    this.#aim = gain;
    if (this.#voices.length !== rotors.length) {
      this.#voices = rotors.map((_, index) => new Voice(this.#rate, 7919 * (index + 1)));
    }
    this.#voices.forEach((voice, index) => {
      const rotor = rotors[index];
      if (rotor !== undefined) {
        voice.toward(rotor, samples);
      }
    });
  }

  /** The next sample, from -1 to 1. */
  next(): number {
    this.#since += 1;
    this.#gain += (this.#aim - this.#gain) * this.#pull;
    let sum = 0;
    for (const voice of this.#voices) {
      sum += voice.next();
    }
    // What is too loud gets rounder and not cut off.
    return Math.tanh(sum * this.#gain);
  }
}
