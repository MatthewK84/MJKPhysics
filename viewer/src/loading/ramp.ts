/** A scale of colors from the design tokens, as light in the scene (#68). */
import { Color } from 'three/webgpu';

import { lightShownAs } from '../overlays/paint.ts';
import { tokenColor } from '../tokens.ts';

/** From little to much in one hue, and from one side of zero over gray to the other. */
export type RampName = 'load' | 'angle';

/** The colors of each scale, `--scale-<name>-0` and on. */
export const RAMP_COLORS = 5;
/** Between two neighbors of these, nobody sees a step. */
const STEPS = 64;

/** The design tokens of the scale called `name`, without their dashes. */
export function rampTokens(name: RampName): readonly string[] {
  return Array.from({ length: RAMP_COLORS }, (_, index) => `scale-${name}-${String(index)}`);
}

export class Ramp {
  readonly #lights: readonly Color[];

  /** With `colors` at even distances, for a camera with this `exposure`. */
  constructor(colors: readonly Color[], exposure: number) {
    this.#lights = Array.from({ length: STEPS + 1 }, (_, step) => {
      const place = (step / STEPS) * (colors.length - 1);
      const below = Math.min(Math.floor(place), colors.length - 2);
      const color = new Color().copy(colors[below] ?? new Color());
      return lightShownAs(color.lerp(colors[below + 1] ?? color, place - below), exposure);
    });
  }

  /** The scale called `name`. */
  static called(name: RampName, exposure: number): Ramp {
    return new Ramp(rampTokens(name).map(tokenColor), exposure);
  }

  /** The color for `share` of the way from the scale's start to its end; past them, that of the end. */
  at(share: number): Color {
    const step = Math.round(Math.min(Math.max(share, 0), 1) * STEPS);
    return this.#lights[step] ?? new Color();
  }
}
