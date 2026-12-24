/** From a device's number for a stick to the stick's position: range, deadband and expo. */

/** What a device reports for a stick at its two ends and at rest. */
export interface Range {
  readonly low: number;
  readonly center: number;
  readonly high: number;
}

/** How a stick answers. */
export interface Feel {
  /** The share of the travel around the middle that counts as released, from 0 to below 1. */
  readonly deadband: number;
  /** From 0, a straight line, to 1, a cube: how much gentler the middle is. The ends stay. */
  readonly expo: number;
}

function clamped(value: number): number {
  return Math.min(Math.max(value, -1), 1);
}

/** `raw` as a share of the travel on its side of the center, from −1 to 1. */
export function calibrated(raw: number, { low, center, high }: Range): number {
  const travel = raw < center ? center - low : high - center;
  return travel > 0 ? clamped((raw - center) / travel) : 0;
}

/** The stick at `value`, from −1 to 1, with its deadband and expo. It still reaches both ends. */
export function shaped(value: number, { deadband, expo }: Feel): number {
  const size = Math.max(Math.abs(value) - deadband, 0) / (1 - deadband);
  return Math.sign(value) * ((1 - expo) * size + expo * size ** 3);
}
