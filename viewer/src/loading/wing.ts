/** The lift along the main wing, and threads that show how the air meets it (#68). */
import { Vector3 } from 'three/webgpu';
import type { Color } from 'three/webgpu';

import { toRenderPosition } from '../frames.ts';
import type { NedVector } from '../frames.ts';
import type { Lines } from './lines.ts';
import type { StripLoads } from './loads.ts';
import type { Ramp } from './ramp.ts';
import { MOST_ANGLE_RAD } from './scales.ts';

/** A thread for every other strip. */
export const THREADS_APART = 2;
/** The threads start this part of their length above the wing, whose skin would hide them. */
const ABOVE = 0.25;

/** The height of a strip's lift over the wing, body axes, with `perMeter` N/m to a meter. */
export function liftTop({ place, liftNM }: StripLoads, perMeter: number): NedVector {
  return [place[0], place[1], place[2] - liftNM / perMeter];
}

/** Both ends of a thread `lengthM` long: the way the air goes past the strip, body axes. */
export function threadOf(
  { place: [x, y, z], alphaRad }: StripLoads,
  lengthM: number,
): readonly [start: NedVector, end: NedVector] {
  const [back, up] = [lengthM * Math.cos(alphaRad), lengthM * Math.sin(alphaRad)];
  const top = z - ABOVE * lengthM;
  return [
    [x, y, top],
    [x - back, y, top - up],
  ];
}

/** The share of the way along the scale of angles at which `alphaRad` is: zero is in its middle. */
export function angleShare(alphaRad: number): number {
  return 0.5 + (0.5 * alphaRad) / MOST_ANGLE_RAD;
}

function drawn(place: NedVector): Vector3 {
  return new Vector3(...toRenderPosition(place));
}

/** Adds a line over the wing as high as the lift, with a rung down to each strip. */
export function drawLift(
  lines: Lines,
  strips: readonly StripLoads[],
  { perMeter, color }: { readonly perMeter: number; readonly color: Color },
): void {
  const tops = strips.map((strip) => drawn(liftTop(strip, perMeter)));
  strips.forEach(({ place }, index) => {
    const [top, next] = [tops[index], tops[index + 1]];
    if (top === undefined) {
      return;
    }
    lines.add(drawn(place), top, color);
    if (next !== undefined) {
      lines.add(top, next, color);
    }
  });
}

/** Adds the threads, each `lengthM` long and in the color of its angle. */
export function drawThreads(
  lines: Lines,
  strips: readonly StripLoads[],
  { lengthM, ramp }: { readonly lengthM: number; readonly ramp: Ramp },
): void {
  for (let index = 0; index < strips.length; index += THREADS_APART) {
    const strip = strips[index];
    if (strip !== undefined) {
      const [start, end] = threadOf(strip, lengthM);
      lines.add(drawn(start), drawn(end), ramp.at(angleShare(strip.alphaRad)));
    }
  }
}
