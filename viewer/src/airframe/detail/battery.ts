/** A battery in its wrap, with its label, and straps around it if it is a big one. */
import type { Box } from '../shape.ts';
import { block } from '../solids.ts';
import { finished } from './finish.ts';
import type { Finish } from './finish.ts';
import type { Finishes, Part } from './parts.ts';
import type { BufferGeometry } from 'three/webgpu';
import { roundedBlock } from './solids.ts';

/** A battery shorter than this is held without straps. */
const STRAPPED_M = 0.08;
/** The straps' width and thickness. */
const STRAP = { widthM: 0.014, thickM: 0.0012 } as const;

export function batteryParts(battery: Box, finishes: Finishes): readonly Part[] {
  const [length, width, height] = battery.size;
  const [x, y, z] = battery.center;
  const part = (finish: Finish, geometry: BufferGeometry): Part => ({
    kind: 'battery',
    geometry: finished(geometry, finish),
  });
  const { widthM, thickM } = STRAP;
  const straps =
    length < STRAPPED_M
      ? []
      : [-0.24, 0.24].map((ahead) =>
          part(
            finishes.rubber,
            block({
              center: [x + ahead * length, y, z],
              size: [widthM, width + 2 * thickM, height + 2 * thickM],
            }),
          ),
        );
  const label = block({
    center: battery.center,
    size: [0.3 * length, 1.004 * width, 0.5 * height],
  });
  return [
    part(finishes.battery, roundedBlock(battery, 0.12 * height, 0.1 * height)),
    part(finishes.label, label),
    ...straps,
  ];
}
