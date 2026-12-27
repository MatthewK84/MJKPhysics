/**
 * Motors: a brushless one with its bell around the windings, and the small brushed one of a palm-size
 * quadrotor. Sizes are over the motor's radius or height, which the airframe file gives.
 */
import type { BufferGeometry } from 'three/webgpu';

import type { NedVector } from '../../frames.ts';
import { HUB } from '../coverage.ts';
import type { RotorShape } from '../shape.ts';
import { cross, moved } from '../vectors.ts';
import { fitting } from './parts.ts';
import type { Finishes, Part } from './parts.ts';
import { drum, turnedPart } from './solids.ts';
import type { ProfilePoint } from './solids.ts';

/** A motor's place and size. */
export interface MotorSize {
  readonly rotor: RotorShape;
  readonly radiusM: number;
  readonly heightM: number;
  /** Of the propeller it turns. */
  readonly propellerRadiusM: number;
}

/** Heights below the hub, over the motor's height. */
const OUTRUNNER = { bell: 0.68, windings: 0.86, slots: 12 } as const;

/** The nut that holds the propeller. */
function nut({ rotor, radiusM, propellerRadiusM }: MotorSize, finishes: Finishes): readonly Part[] {
  const top = moved(rotor.hub, rotor.axis, (HUB.height * propellerRadiusM) / 2);
  const profile: readonly ProfilePoint[] = [
    [0, 0],
    [0, 0.34 * radiusM],
    [0.12 * radiusM, 0.34 * radiusM],
    [0.4 * radiusM, 0.24 * radiusM],
    [0.55 * radiusM, 0.1 * radiusM],
    [0.58 * radiusM, 0],
  ];
  return fitting(finishes.steel, turnedPart(top, rotor.axis, profile, 16));
}

/** Two directions square to `axis` and to each other. */
function across(axis: NedVector): readonly [NedVector, NedVector] {
  const rough = cross(axis, Math.abs(axis[0]) < 0.9 ? [1, 0, 0] : [0, 1, 0]);
  const length = Math.hypot(...rough);
  const first = moved([0, 0, 0], rough, 1 / length);
  return [first, cross(axis, first)];
}

/** The coils under the bell. */
function windings({ rotor, radiusM, heightM }: MotorSize): readonly BufferGeometry[] {
  const [first, second] = across(rotor.axis);
  const bottom = moved(rotor.hub, rotor.axis, -OUTRUNNER.windings * heightM);
  const tall = (OUTRUNNER.windings - OUTRUNNER.bell + 0.02) * heightM;
  return Array.from({ length: OUTRUNNER.slots }, (_, slot) => {
    const angle = (2 * Math.PI * slot) / OUTRUNNER.slots;
    const out = moved(bottom, first, 0.74 * radiusM * Math.cos(angle));
    const at = moved(out, second, 0.74 * radiusM * Math.sin(angle));
    return drum(at, rotor.axis, tall, 0.17 * radiusM, 8);
  });
}

/** A brushless motor: base, windings, and the bell that turns around them. */
export function outrunner(size: MotorSize, finishes: Finishes): readonly Part[] {
  const { rotor, radiusM, heightM, propellerRadiusM } = size;
  const base = moved(rotor.hub, rotor.axis, -heightM);
  const underHub = (HUB.height * propellerRadiusM) / 2;
  const lip = moved(rotor.hub, rotor.axis, -OUTRUNNER.bell * heightM);
  const tall = OUTRUNNER.bell * heightM - underHub;
  const bell: readonly ProfilePoint[] = [
    [0, 0],
    [0, 0.97 * radiusM],
    [0.03 * tall, radiusM],
    [0.62 * tall, radiusM],
    [0.65 * tall, 0.96 * radiusM],
    [0.68 * tall, radiusM],
    [0.76 * tall, radiusM],
    [0.9 * tall, 0.72 * radiusM],
    [0.92 * tall, 0.36 * radiusM],
    [tall, 0.32 * radiusM],
    [tall, 0],
  ];
  return [
    ...fitting(finishes.bell, turnedPart(lip, rotor.axis, bell, 32)),
    ...fitting(
      finishes.steel,
      drum(base, rotor.axis, (1 - OUTRUNNER.windings) * heightM, 0.9 * radiusM),
      drum(base, rotor.axis, (1 - OUTRUNNER.bell) * heightM, 0.55 * radiusM),
    ),
    ...fitting(finishes.copper, ...windings(size)),
    ...nut(size, finishes),
  ];
}

/** A small brushed motor: a plain can with its shaft. */
export function canMotor(
  { rotor, radiusM, heightM }: MotorSize,
  finishes: Finishes,
): readonly Part[] {
  const base = moved(rotor.hub, rotor.axis, -heightM);
  return fitting(
    finishes.steel,
    drum(base, rotor.axis, 0.9 * heightM, radiusM),
    drum(base, rotor.axis, heightM, 0.3 * radiusM, 12),
  );
}
