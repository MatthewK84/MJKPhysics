/**
 * The colors of three.js's sky (SkyMesh), computed here as its shader computes them, without clouds
 * or the sun's disk. The shader's brightness has no unit, and its blue is several times too strong.
 * Adding up its light over the whole sky gives the two numbers that correct both.
 *
 * The model is Preetham, Shirley and Smits (1999) as simplified by the shader's authors, whose
 * constants these are. A browser test compares the light on a card with `daylight.ts`, so a
 * change to the shader in a new three.js is caught.
 */
import type { RenderVector } from '../frames.ts';

/** Linear red, green and blue. */
export type Rgb = readonly [red: number, green: number, blue: number];

/** What the shader is set to: a clear day. */
export const SKY = { turbidity: 2.5, rayleigh: 1.2, mie: 0.005, mieForward: 0.8 } as const;

const RAYLEIGH: Rgb = [5.804542996261093e-6, 1.3562911419845635e-5, 3.0265902468824876e-5];
const MIE: Rgb = [1.8399918514433978e14, 2.7798023919660528e14, 4.0790479543861094e14];
const RAYLEIGH_HEIGHT_M = 8400;
const MIE_HEIGHT_M = 1250;
const NIGHT: Rgb = [0, 0.0003, 0.00075];
const OUTPUT_SCALE = 0.04;

/** The luminance of a linear color, green counting most. */
export function luminance([red, green, blue]: Rgb): number {
  return 0.2126 * red + 0.7152 * green + 0.0722 * blue;
}

function map(color: Rgb, change: (value: number, channel: 0 | 1 | 2) => number): Rgb {
  return [change(color[0], 0), change(color[1], 1), change(color[2], 2)];
}

/** Scattering by air and by haze, per meter. */
const BETA_RAYLEIGH = map(RAYLEIGH, (value) => value * SKY.rayleigh);
const BETA_MIE = map(MIE, (value) => 0.434 * 0.2 * SKY.turbidity * 1e-17 * value * SKY.mie);

/** The share of light that crosses the air from height `up`, the sine of the angle above ground. */
function transmitted(up: number): Rgb {
  const zenith = Math.acos(Math.max(0, up));
  const path = 1 / (Math.cos(zenith) + 0.15 * (93.885 - (zenith * 180) / Math.PI) ** -1.253);
  return map(BETA_RAYLEIGH, (value, channel) =>
    Math.exp(-(value * RAYLEIGH_HEIGHT_M + BETA_MIE[channel] * MIE_HEIGHT_M) * path),
  );
}

/** The sky's color in `direction`, in the shader's own scale. Both vectors have length 1. */
function unscaledSky(direction: RenderVector, sun: RenderVector): Rgb {
  const strength =
    1000 * Math.max(0, 1 - Math.exp(-(1.6110731556870734 - Math.acos(sun[1])) / 1.5));
  const cosine = direction[0] * sun[0] + direction[1] * sun[1] + direction[2] * sun[2];
  const rayleighPhase = (3 / (16 * Math.PI)) * (1 + (0.5 * cosine + 0.5) ** 2);
  const g = SKY.mieForward;
  const miePhase = ((1 - g * g) / (4 * Math.PI)) * (1 - 2 * g * cosine + g * g) ** -1.5;
  const through = transmitted(direction[1]);
  const lowSun = Math.min(1, Math.max(0, (1 - sun[1]) ** 5));
  return map(through, (share, channel) => {
    const [rayleigh, mie] = [BETA_RAYLEIGH[channel], BETA_MIE[channel]];
    const source = (strength * (rayleigh * rayleighPhase + mie * miePhase)) / (rayleigh + mie);
    const tint = 1 - lowSun + lowSun * Math.sqrt(source * share);
    const scattered = (source * (1 - share)) ** 1.5 * tint;
    return (scattered + 0.1 * share) * OUTPUT_SCALE + NIGHT[channel];
  });
}

const HEIGHTS = 64;
const TURNS = 128;

/** The light of the unscaled sky on level ground: each direction's color × sine, added up. */
function unscaledLight(sun: RenderVector): Rgb {
  const total: [number, number, number] = [0, 0, 0];
  for (let height = 0; height < HEIGHTS; height += 1) {
    // Steps equal in sine squared each cast an equal share.
    const up = Math.sqrt((height + 0.5) / HEIGHTS);
    const across = Math.sqrt(1 - up * up);
    for (let turn = 0; turn < TURNS; turn += 1) {
      const angle = (2 * Math.PI * (turn + 0.5)) / TURNS;
      const color = unscaledSky([across * Math.cos(angle), up, across * Math.sin(angle)], sun);
      total[0] += color[0];
      total[1] += color[1];
      total[2] += color[2];
    }
  }
  return map(total, (sum) => (Math.PI * sum) / (HEIGHTS * TURNS));
}

/** The blue in daylight of 10,000 K, whose luminance is 1: measured clear skies are close to it. */
const SKYLIGHT_BLUE = 1.403;

/** What turns the shader's colors into kcd/m². */
export interface SkyFit {
  readonly scale: number;
  /** How much of each color's difference from gray to keep, from 0 to 1. */
  readonly colorfulness: number;
}

/** Fits the sky to cast `illuminanceKlx` on level ground, colored like measured skylight. */
export function fitSky(sun: RenderVector, illuminanceKlx: number): SkyFit {
  const light = unscaledLight(sun);
  const illuminance = luminance(light);
  return {
    scale: illuminanceKlx / illuminance,
    colorfulness: Math.min(1, (SKYLIGHT_BLUE - 1) / (light[2] / illuminance - 1)),
  };
}

/** A color of the shader, in kcd/m². */
export function fitted(color: Rgb, { scale, colorfulness }: SkyFit): Rgb {
  const gray = luminance(color);
  return map(color, (value) => scale * (gray + colorfulness * (value - gray)));
}

/** The horizon's color, averaged all the way around, in kcd/m². */
export function horizonColor(sun: RenderVector, fit: SkyFit): Rgb {
  const colors = Array.from({ length: TURNS }, (_, turn) => {
    const angle = (2 * Math.PI * turn) / TURNS;
    return unscaledSky([Math.cos(angle), 0, Math.sin(angle)], sun);
  });
  const average = map([0, 0, 0], (_, channel) =>
    colors.reduce((sum, color) => sum + color[channel] / TURNS, 0),
  );
  return fitted(average, fit);
}

/** Sunlight's color after crossing the air, with luminance 1. */
export function sunColor(sun: RenderVector): Rgb {
  const through = transmitted(sun[1]);
  return map(through, (value) => value / luminance(through));
}
