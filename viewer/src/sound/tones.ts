/**
 * How loud a rotor is, tone by tone, from what it carries (#69): Gutin's steady tones, and those of blades that
 * meet uneven air. Every level is the peak of the pressure at 1 m from the hub, Pa.
 */

/** The speed of sound at 15 °C, m/s. */
export const SOUND_MS = 340.3;
const DENSITY = 1.225;
/** The tones of the blades that are heard: what is above the eighth is far below the others. */
export const TONES = 8;
/** Gutin puts all of a blade's load at this part of its radius. */
const LOAD_AT = 0.8;
/** The part of the power in a hover that moves air; the rest is the blades' drag. */
const HOVER_FIGURE = 0.6;
/** Guesses, as no measurement here has them: how much of the thrust comes and goes as a blade passes, in ... */
const UNEVEN = 0.05;
/** ... and how loud the hiss of the air behind the blades is, over the first of those tones. */
const HISS = 0.5;
/** Eddies leave a blade about this often in a radian: a Strouhal number of 0.2 at 70% of a radius 50 times as long
 * as the blade is thick. */
const HISS_HZ_PER_RAD_S = 7;
const HIGHEST_HISS_HZ = 8000;
/** The pole pairs of a motor with 14 magnets, as most have that carry propellers of this size. */
export const POLE_PAIRS = 7;
/** Smaller propellers sit on motors with brushes, which have no such tone. */
const LEAST_MOTOR_M = 0.05;
/** How loud the motor is over the first uneven tone. By ear too. */
const WHINE = 0.12;
/** Enough terms of the series for an argument up to 8, far beyond any tip below the speed of sound. */
const TERMS = 24;

/** One rotor at one moment, as heard from a place. */
export interface Heard {
  readonly radiusM: number;
  readonly blades: number;
  readonly speedRadS: number;
  readonly thrustN: number;
  /** The cosine of the angle between the way of its thrust and the way to the listener. */
  readonly ahead: number;
}

/** The peaks of what a rotor sends toward the listener. */
export interface Levels {
  /** Of the blades' first tone and those above it. */
  readonly tones: readonly number[];
  readonly hiss: number;
  readonly hissHz: number;
  readonly whine: number;
}

export const SILENT: Levels = {
  tones: Array.from({ length: TONES }, () => 0),
  hiss: 0,
  hissHz: HIGHEST_HISS_HZ,
  whine: 0,
};

/** The Bessel function of the first kind of the whole number `order`, for `x` up to 8, by its series. */
export function bessel(order: number, x: number): number {
  let term = 1;
  for (let factor = 1; factor <= order; factor += 1) {
    term *= x / 2 / factor;
  }
  let sum = term;
  for (let index = 1; index <= TERMS; index += 1) {
    term *= -((x / 2) ** 2) / (index * (index + order));
    sum += term;
  }
  return sum;
}

/** The blades' first tone, Hz: Eq. (SOUND-1). */
export function bladeHz({ blades, speedRadS }: Pick<Heard, 'blades' | 'speedRadS'>): number {
  return (blades * Math.abs(speedRadS)) / (2 * Math.PI);
}

/** The peak of the steady load's tone number `tone` at 1 m: Eq. (SOUND-2). */
export function gutinPa(rotor: Heard, tone: number): number {
  const { radiusM, blades, thrustN, ahead } = rotor;
  const speed = Math.abs(rotor.speedRadS);
  const arm = LOAD_AT * radiusM;
  const order = tone * blades;
  const wash = Math.sqrt(Math.abs(thrustN) / (2 * DENSITY * Math.PI * radiusM ** 2));
  const drag = (Math.abs(thrustN) * wash * SOUND_MS) / (HOVER_FIGURE * speed ** 2 * arm ** 2);
  const beside = Math.sqrt(Math.max(1 - ahead ** 2, 0));
  const spread = bessel(order, (order * speed * arm * beside) / SOUND_MS);
  return ((order * speed) / (2 * Math.PI * SOUND_MS)) * (drag - thrustN * ahead) * spread;
}

/** The peak of the uneven load's tone number `tone` at 1 m: Eq. (SOUND-3). */
export function unevenPa(rotor: Heard, tone: number): number {
  const omega = 2 * Math.PI * bladeHz(rotor) * tone;
  const force = (UNEVEN * Math.abs(rotor.thrustN)) / tone ** 2;
  return (omega * force * Math.abs(rotor.ahead)) / (4 * Math.PI * SOUND_MS);
}

/** What `rotor` sends toward the listener. Nothing if it stands still. */
export function levelsOf(rotor: Heard): Levels {
  const speed = Math.abs(rotor.speedRadS);
  if (!(speed > 1) || !Number.isFinite(rotor.thrustN)) {
    return SILENT;
  }
  // From the side the uneven tone would be silent, but eddies and motors are heard from everywhere.
  const around = unevenPa({ ...rotor, ahead: 1 }, 1);
  return {
    tones: Array.from({ length: TONES }, (_, index) =>
      Math.hypot(gutinPa(rotor, index + 1), unevenPa(rotor, index + 1)),
    ),
    hiss: HISS * around,
    hissHz: Math.min(HISS_HZ_PER_RAD_S * speed, HIGHEST_HISS_HZ),
    whine: rotor.radiusM < LEAST_MOTOR_M ? 0 : WHINE * around,
  };
}
