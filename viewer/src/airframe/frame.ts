/**
 * Everything of an airframe that does not turn: body, arms, motors, battery and landing gear, or, for
 * an aircraft with wings, its wings, fuselages, motors and battery.
 *
 * The sizes come from the airframe file; the book's Airframe shapes page lists what is drawn from what
 * the file does not say. What the frame is made of picks its kind: carbon plates, a circuit board or a
 * molded shell.
 */
import type { BufferGeometry } from 'three/webgpu';

import type { NedVector } from '../frames.ts';
import { batteryParts } from './detail/battery.ts';
import { boardBody, fitsBoard } from './detail/board.ts';
import { carbonBody } from './detail/carbon.ts';
import { moldedBody } from './detail/molded.ts';
import type { ArmEnds } from './detail/molded.ts';
import { canMotor, outrunner } from './detail/motor.ts';
import { fitting, framePart, mergedParts } from './detail/parts.ts';
import type { Finishes, Part, PartKind } from './detail/parts.ts';
import { drum } from './detail/solids.ts';
import { frontBand, landingGear, motorMount } from './detail/stand.ts';
import { fuselageGeometry } from './fuselage.ts';
import { hasWings, rotorsOf } from './shape.ts';
import type { AirframeShape, Box, PropellerShape, RotorShape } from './shape.ts';
import { rod } from './solids.ts';
import { dot, moved } from './vectors.ts';
import { fixedWings } from './wing.ts';

/** Where the arm meets the rotor's axis: the axis's nearest point to the body's center. */
export function armEnd({ hub, axis }: RotorShape, { center }: Box): NedVector {
  return moved(hub, axis, -dot(moved(hub, center, -1), axis));
}

/** The motor of an aircraft with wings: between its hub and the center of mass, whichever way it faces. */
function wingMotor(
  { motorDiameterM, motorHeightM }: AirframeShape,
  { hub, axis }: RotorShape,
  finishes: Finishes,
): readonly Part[] {
  const back: NedVector = dot(hub, axis) < 0 ? axis : [-axis[0], -axis[1], -axis[2]];
  return fitting(finishes.bell, drum(hub, back, motorHeightM, motorDiameterM / 2));
}

function wingedParts(shape: AirframeShape, finishes: Finishes): readonly Part[] {
  return [
    ...[...fixedWings(shape), ...shape.fuselages.map(fuselageGeometry)].map(framePart),
    ...rotorsOf(shape).flatMap((rotor) => wingMotor(shape, rotor, finishes)),
  ];
}

function motorsOf(
  shape: AirframeShape,
  { rotors, radiusM }: PropellerShape,
  draw: typeof outrunner,
  finishes: Finishes,
): readonly Part[] {
  const { motorDiameterM, motorHeightM } = shape;
  const size = { radiusM: motorDiameterM / 2, heightM: motorHeightM, propellerRadiusM: radiusM };
  return rotors.flatMap((rotor) => draw({ ...size, rotor }, finishes));
}

/** A quadrotor that is its own circuit board. */
function boardParts(shape: AirframeShape, finishes: Finishes): readonly Part[] {
  return [
    ...boardBody(shape, finishes),
    ...shape.propellers.flatMap((kind) => motorsOf(shape, kind, canMotor, finishes)),
  ];
}

/** A body with arms, each with a motor at its end. */
function armedParts(shape: AirframeShape, finishes: Finishes): readonly Part[] {
  const { armWidthM, body, frameMaterial, landingGear: gear } = shape;
  const isCarbon = frameMaterial === 'carbon-fiber';
  const ends: ArmEnds = {
    heightM: isCarbon ? armWidthM : Math.min(armWidthM, body.size[2]),
    endOf: (rotor) => armEnd(rotor, body),
  };
  const tubes = rotorsOf(shape).map((rotor) =>
    framePart(rod(body.center, ends.endOf(rotor), armWidthM / 2)),
  );
  return [
    ...(isCarbon ? [...carbonBody(shape, finishes), ...tubes] : moldedBody(shape, ends, finishes)),
    ...rotorsOf(shape).flatMap((rotor) => [
      ...frontBand(shape, rotor, ends, finishes),
      ...motorMount(shape, rotor, ends, finishes),
    ]),
    ...shape.propellers.flatMap((kind) => motorsOf(shape, kind, outrunner, finishes)),
    ...(gear === undefined ? [] : landingGear(shape, gear, finishes)),
  ];
}

function bodyOf(
  shape: AirframeShape,
): (shape: AirframeShape, finishes: Finishes) => readonly Part[] {
  if (hasWings(shape)) {
    return wingedParts;
  }
  return fitsBoard(shape) ? boardParts : armedParts;
}

/** The vehicle without what turns: one geometry for each kind of part it has. */
export function frameGeometries(
  shape: AirframeShape,
  finishes: Finishes,
): ReadonlyMap<PartKind, BufferGeometry> {
  const { battery } = shape;
  return mergedParts([
    ...bodyOf(shape)(shape, finishes),
    ...(battery === undefined ? [] : batteryParts(battery, finishes)),
  ]);
}
