/**
 * One rotor's sound (#69). What it sends goes into a line as long as the air is deep, and the listener reads it
 * where the sound that arrives now was: so it comes late, and higher from a rotor that comes closer.
 */
import { POLE_PAIRS, SILENT, SOUND_MS } from './tones.ts';
import type { Levels } from './tones.ts';

/** A rotor as the page says it is. */
export interface Rotor {
  /** Turns of the shaft in a second of the clock. */
  readonly shaftHz: number;
  readonly blades: number;
  readonly levels: Levels;
  /** From where the hub was when it sent what is heard now, to the listener. */
  readonly distanceM: number;
}

/** What is in the air: 2^17 samples are 2.7 s and 900 m at 48 kHz. */
const LINE = 2 ** 17;
/** A listener this much faster than sound was somewhere else, and has not moved. */
const JUMP = 0.5;
/** How long the sound takes to change over then. */
const CHANGE_S = 0.01;
/** Nearer than this a hub is not a point. */
const NEAREST_M = 0.3;
/** How much the hiss comes and goes as the blades pass. */
const BEAT = 0.5;
/** The motor's second tone: six steps for each turn of its field, and their loudness over the first. */
const STEPS = { times: 6, share: 0.4 } as const;
const TURN = 2 * Math.PI;

/** A number that goes straight to the next. */
class Glide {
  #now: number;
  #step = 0;

  constructor(now: number) {
    this.#now = now;
  }

  get now(): number {
    return this.#now;
  }

  toward(next: number, samples: number): void {
    this.#step = (next - this.#now) / samples;
  }

  advance(): number {
    this.#now += this.#step;
    return this.#now;
  }

  hold(): void {
    this.#step = 0;
  }
}

/** Noise with a middle and no steps: white noise through a resonance. */
class Hiss {
  #seed: number;
  #low = 0;
  #band = 0;

  constructor(seed: number) {
    this.#seed = seed;
  }

  /** The next sample, with most of it near `hz` of `rate`; about as strong as a sine with the peak 1. */
  next(hz: number, rate: number): number {
    // Numerical Recipes' generator: the same noise in every run.
    this.#seed = (Math.imul(this.#seed, 1_664_525) + 1_013_904_223) >>> 0;
    const white = this.#seed / 2 ** 31 - 1;
    const pull = 2 * Math.sin((Math.PI * Math.min(hz, rate / 6)) / rate);
    this.#low += pull * this.#band;
    this.#band += pull * (white - this.#low - this.#band);
    return this.#band * 1.6;
  }
}

/** Reads a line of samples that is written around and around. */
function read(line: Float32Array, written: number, delay: number): number {
  const at = written - delay;
  const whole = Math.floor(at);
  const one = line[whole & (LINE - 1)] ?? 0;
  const next = line[(whole + 1) & (LINE - 1)] ?? 0;
  return one + (next - one) * (at - whole);
}

export class Voice {
  readonly #rate: number;
  readonly #line = new Float32Array(LINE);
  readonly #hiss: Hiss;
  readonly #hz = new Glide(0);
  readonly #tones = SILENT.tones.map(() => new Glide(0));
  readonly #hissing = new Glide(0);
  readonly #whine = new Glide(0);
  readonly #delay = new Glide(0);
  #blades = 2;
  #hissHz = SILENT.hissHz;
  #written = 0;
  #turn = 0;
  #left = 0;
  /** Where the listener was before a jump, and how much of the sound is still from there. */
  #before = 0;
  #share = 0;
  #begun = false;

  /** For `rate` samples in a second; `seed` makes its noise its own. */
  constructor(rate: number, seed: number) {
    this.#rate = rate;
    this.#hiss = new Hiss(seed);
  }

  /** Has the rotor be as `rotor` says in `samples` from now. */
  toward({ shaftHz, blades, levels, distanceM }: Rotor, samples: number): void {
    this.#left = samples;
    this.#blades = blades;
    this.#hissHz = levels.hissHz;
    this.#hz.toward(shaftHz, samples);
    this.#tones.forEach((tone, index) => {
      tone.toward(levels.tones[index] ?? 0, samples);
    });
    this.#hissing.toward(levels.hiss, samples);
    this.#whine.toward(levels.whine, samples);
    const delay = Math.min((distanceM / SOUND_MS) * this.#rate, LINE - 2 * samples);
    if (!this.#begun || Math.abs(delay - this.#delay.now) > JUMP * samples) {
      this.#before = this.#delay.now;
      this.#share = this.#begun ? 1 : 0;
      this.#delay.toward(delay, 1);
      this.#delay.advance();
      this.#delay.hold();
    } else {
      this.#delay.toward(delay, samples);
    }
    this.#begun = true;
  }

  /** The next sample at the listener, Pa. */
  next(): number {
    if (this.#left === 0) {
      this.#hold();
    }
    this.#left -= 1;
    this.#line[this.#written & (LINE - 1)] = this.#sent();
    const delay = this.#delay.advance();
    const near = NEAREST_M / SOUND_MS;
    const heard = (samples: number): number =>
      read(this.#line, this.#written, samples) / (SOUND_MS * Math.max(samples / this.#rate, near));
    let sound = heard(delay);
    if (this.#share > 0) {
      sound += (heard(this.#before) - sound) * this.#share;
      this.#share -= 1 / (CHANGE_S * this.#rate);
    }
    this.#written += 1;
    return sound;
  }

  #hold(): void {
    for (const glide of [this.#hz, this.#hissing, this.#whine, this.#delay, ...this.#tones]) {
      glide.hold();
    }
  }

  /** What the rotor sends now, as it is 1 m away. */
  #sent(): number {
    const turn = this.#turn + this.#hz.advance() / this.#rate;
    this.#turn = turn - Math.floor(turn);
    const angle = TURN * this.#blades * this.#turn;
    // Each tone's sine from the two below it: sin(n a) = 2 cos(a) sin((n-1) a) - sin((n-2) a).
    const twice = 2 * Math.cos(angle);
    let [below, sine, sum] = [0, Math.sin(angle), 0];
    const first = sine;
    for (const tone of this.#tones) {
      sum += tone.advance() * sine;
      [below, sine] = [sine, twice * sine - below];
    }
    const field = TURN * POLE_PAIRS * this.#turn;
    const whine = Math.sin(field) + STEPS.share * Math.sin(STEPS.times * field);
    const hiss = this.#hiss.next(this.#hissHz, this.#rate) * (1 + BEAT * first);
    return sum + this.#whine.advance() * whine + this.#hissing.advance() * hiss;
  }
}
