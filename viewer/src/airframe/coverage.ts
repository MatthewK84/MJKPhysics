/**
 * How much of the time a turning blade covers a point while a camera's shutter is open (#37).
 *
 * This is the whole rule in plain numbers. `blur.ts` draws the same rule on the graphics card, and
 * the browser tests compare the two. Angles are in the direction the rotor turns.
 */
import type { BladeStation, PropellerShape } from './shape.ts';

/** The hub's radius and height, over the tip radius. */
export const HUB = { radius: 0.07, height: 0.09 } as const;
/** Where a blade starts, inside the hub, over the tip radius. */
const ROOT_RATIO = 0.03;
/** Of the chord, from the leading edge: where blade element theory puts a section's forces. */
export const QUARTER_CHORD = 0.25;
/** The radius that stands for the whole blade, over the tip radius. */
const TYPICAL_RATIO = 0.75;
/** Blades give way to their blur between these sweeps, in widths of a typical blade section. */
const HANDOVER = [0.25, 1] as const;

/** What a propeller's coverage depends on. */
export type Blades = Pick<PropellerShape, 'radiusM' | 'blades' | 'stations'>;

/** A blade's stations from inside the hub to the tip. */
export function bladeRings({ stations }: Blades): readonly BladeStation[] {
  const [first] = stations;
  if (first === undefined) {
    return [];
  }
  const chordRatio = Math.min(first.chordRatio, HUB.radius);
  return [{ ...first, radiusRatio: ROOT_RATIO, chordRatio }, ...stations];
}

/** The width of a blade at `station` seen along the rotor's axis, in meters: chord times cos(twist). */
export function widthAt({ chordRatio, twistRad }: BladeStation, radiusM: number): number {
  return chordRatio * radiusM * Math.cos(twistRad);
}

/** The angle between one blade and the next. */
export function bladeSpacing({ blades }: Blades): number {
  return (2 * Math.PI) / blades;
}

/** The width of a blade at radius `atM` seen along the axis, in meters; 0 past its ends. */
export function bladeWidth(propeller: Blades, atM: number): number {
  const ratio = atM / propeller.radiusM;
  const rings = bladeRings(propeller);
  const outer = rings.findIndex(({ radiusRatio }) => radiusRatio >= ratio);
  const [from, to] = [rings[outer - 1], rings[outer]];
  if (from === undefined || to === undefined) {
    return 0;
  }
  const share = (ratio - from.radiusRatio) / (to.radiusRatio - from.radiusRatio);
  const { radiusM } = propeller;
  return widthAt(from, radiusM) * (1 - share) + widthAt(to, radiusM) * share;
}

/** The angle a blade covers at radius `atM`, at most the spacing of the blades. */
function bladeAngle(propeller: Blades, atM: number): number {
  return Math.min(bladeWidth(propeller, atM) / atM, bladeSpacing(propeller));
}

/** The angle a rotor turns while the shutter is open: Eq. (BLUR-1). */
export function sweepOf(speedRadS: number, shutterS: number): number {
  return Math.abs(speedRadS) * shutterS;
}

/** The share of the time that blades cover radius `atM` over whole turns: Eq. (BLUR-2). */
export function diskCoverage(propeller: Blades, atM: number): number {
  return bladeAngle(propeller, atM) / bladeSpacing(propeller);
}

/**
 * The share of the time that blades cover a point while they turn by `sweepRad`: Eq. (BLUR-3).
 *
 * The point is at radius `atM`, `aheadRad` ahead of where the first blade is halfway through. From one
 * blade spacing on, it is the coverage over whole turns, which the formula gives there exactly.
 */
export function smearCoverage(
  propeller: Blades,
  atM: number,
  aheadRad: number,
  sweepRad: number,
): number {
  const spacing = bladeSpacing(propeller);
  const width = bladeAngle(propeller, atM);
  const sweep = Math.min(sweepRad, spacing);
  // From the middle of the blade, which is behind its quarter chord, to the nearest blade's.
  const away = aheadRad + (0.5 - QUARTER_CHORD) * width;
  const nearest = away - spacing * Math.round(away / spacing);
  const covered = [-spacing, 0, spacing].map((turn) => {
    const overlap = (sweep + width) / 2 - Math.abs(nearest + turn);
    return Math.max(0, Math.min(overlap, sweep, width));
  });
  return covered.reduce((sum, angle) => sum + angle, 0) / sweep;
}

/**
 * How far blades that turn by `sweepRad` have given way to their blur: 0 is all blade, 1 all blur.
 *
 * It is over before the blur is wider than twice a blade, so the two look alike throughout.
 */
export function blurShare(propeller: Blades, sweepRad: number): number {
  const [from, to] = HANDOVER;
  const width = bladeAngle(propeller, TYPICAL_RATIO * propeller.radiusM);
  const share = Math.max(0, Math.min((sweepRad / width - from) / (to - from), 1));
  return share * share * (3 - 2 * share);
}
