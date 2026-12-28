/** The overlays' colors, from the design tokens, as light in the scene (#41). */
import type { Color } from 'three/webgpu';

import { tokenColor } from '../tokens.ts';
import type { Ink } from './marks.ts';
import { lightShownAs } from './paint.ts';

/** Every color has one meaning, on the list, in the scene and in the plots. */
export interface Palette {
  /** The camera's, for which the colors are made. */
  readonly exposure: number;
  /** The body's axes: forward, right and down. */
  readonly axes: readonly [x: Color, y: Color, z: Color];
  readonly world: Color;
  readonly rotors: readonly Color[];
  readonly force: Color;
  readonly moment: Color;
  readonly velocity: Color;
  readonly surface: Color;
  readonly trail: Color;
  readonly ink: Ink;
}

/** The colors for a camera with this `exposure`, for a vehicle with `rotors` rotors. */
export function paletteFor(exposure: number, rotors: number): Palette {
  const light = (name: string): Color => lightShownAs(tokenColor(name), exposure);
  return {
    exposure,
    axes: [light('line-roll'), light('line-pitch'), light('line-yaw')],
    world: light('overlay-world'),
    rotors: Array.from({ length: rotors }, (_, index) => light(`line-rotor-${String(index)}`)),
    force: light('overlay-force'),
    moment: light('overlay-moment'),
    velocity: light('overlay-velocity'),
    surface: light('overlay-surface'),
    trail: light('overlay-trail'),
    ink: { ink: light('text-primary'), paper: light('bg-panel') },
  };
}
