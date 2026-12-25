/**
 * Everything of an airframe that does not turn: body, arms, motors, battery and landing gear, or, for
 * an aircraft with wings, its wings, fuselages, motors and battery.
 *
 * The sizes come from the airframe file; the book's Airframe shapes page lists the proportions
 * used here for what the file does not say. Parts of one material become one geometry, so each
 * material is drawn once.
 */
import type { BufferGeometry } from 'three/webgpu';
import { mergeGeometries } from 'three/addons/utils/BufferGeometryUtils.js';

import type { NedVector } from '../frames.ts';
import { HUB } from './coverage.ts';
import { fuselageGeometry } from './fuselage.ts';
import { hasWings, rotorsOf } from './shape.ts';
import type { AirframeShape, Box, LandingGear, RotorShape } from './shape.ts';
import { bar, between, block, rod } from './solids.ts';
import { dot, moved } from './vectors.ts';
import { fixedWings } from './wing.ts';

/** What a part is made of: the frame's material, molded plastic, and so on. */
export type PartKind = 'frame' | 'trim' | 'motor' | 'battery' | 'front';

/** A part of the vehicle. */
interface Part {
  readonly kind: PartKind;
  readonly geometry: BufferGeometry;
}

/** One plate of a carbon body, over the body's height. */
const PLATE_SHARE = 1 / 16;
/** The electronics between a carbon body's plates, over the body's length and width. */
const ELECTRONICS_SHARE = 0.6;
/** The band on each front arm: where it is along the arm, and its size over the arm's. */
const BAND = { from: 0.62, to: 0.74, over: 1.12 } as const;
/** The upper part of a motor, its bell, over its height. */
const BELL_SHARE = 0.65;
/** Radii over the motor's: the fixed part under the bell, the collar on the arm, and a foot. */
const RADII = { stator: 0.88, collar: 1.2, foot: 0.75, footEnd: 0.4 } as const;
/** Rails over the body's length, their radius over the arms' width, and how far legs lean out. */
const RAIL = { length: 1.7, radius: 0.32, lean: 0.45 } as const;

/** How thick the arms are, from top to bottom. */
function armHeightM({ frameMaterial, armWidthM, body }: AirframeShape): number {
  return frameMaterial === 'carbon-fiber' ? armWidthM : Math.min(armWidthM, body.size[2]);
}

/** How far the body's center is below the hub, along the rotor's axis. */
function drop({ hub, axis }: RotorShape, { center }: Box): number {
  return dot(moved(hub, center, -1), axis);
}

/** Where the arm meets the rotor's axis: the axis's nearest point to the body's center. */
export function armEnd(rotor: RotorShape, body: Box): NedVector {
  return moved(rotor.hub, rotor.axis, -drop(rotor, body));
}

function bodyParts({ body, frameMaterial }: AirframeShape): readonly Part[] {
  if (frameMaterial !== 'carbon-fiber') {
    return [{ kind: 'frame', geometry: block(body) }];
  }
  const [length, width, height] = body.size;
  const thickness = PLATE_SHARE * height;
  const plates = [-1, 1].map((side): Part => {
    const center = moved(body.center, [0, 0, side], (height - thickness) / 2);
    return { kind: 'frame', geometry: block({ center, size: [length, width, thickness] }) };
  });
  const inside: NedVector = [
    ELECTRONICS_SHARE * length,
    ELECTRONICS_SHARE * width,
    height - 2 * thickness,
  ];
  return [...plates, { kind: 'trim', geometry: block({ center: body.center, size: inside }) }];
}

/** An arm from the body's center to `rotor`, with a band if the rotor is in front. */
function armParts(shape: AirframeShape, rotor: RotorShape): readonly Part[] {
  const { armWidthM, body, frameMaterial } = shape;
  const heightM = armHeightM(shape);
  const end = armEnd(rotor, body);
  const length = (from: NedVector, to: NedVector, over: number): BufferGeometry =>
    frameMaterial === 'carbon-fiber'
      ? rod(from, to, (over * armWidthM) / 2)
      : bar(from, to, over * armWidthM, over * heightM);
  const arm: Part = { kind: 'frame', geometry: length(body.center, end, 1) };
  if (rotor.hub[0] <= body.center[0]) {
    return [arm];
  }
  const [from, to] = [between(body.center, end, BAND.from), between(body.center, end, BAND.to)];
  return [arm, { kind: 'front', geometry: length(from, to, BAND.over) }];
}

/** A motor under its hub, and what holds it to the arm. */
function motorParts(shape: AirframeShape, rotor: RotorShape, radiusM: number): readonly Part[] {
  const { body, motorDiameterM, motorHeightM } = shape;
  const motorRadiusM = motorDiameterM / 2;
  const below = (distance: number): NedVector => moved(rotor.hub, rotor.axis, -distance);
  const top = below((HUB.height * radiusM) / 2);
  const split = below(BELL_SHARE * motorHeightM);
  const base = below(motorHeightM);
  const end = armEnd(rotor, body);
  const collar = armHeightM(shape);
  const collarRadiusM = RADII.collar * motorRadiusM;
  const parts: readonly Part[] = [
    { kind: 'motor', geometry: rod(split, top, motorRadiusM) },
    { kind: 'motor', geometry: rod(base, split, RADII.stator * motorRadiusM) },
    {
      kind: 'trim',
      geometry: rod(
        moved(end, rotor.axis, -0.6 * collar),
        moved(end, rotor.axis, 0.6 * collar),
        collarRadiusM,
      ),
    },
  ];
  // A motor that starts above the arm stands on a mount.
  return drop(rotor, body) > motorHeightM
    ? [...parts, { kind: 'trim', geometry: rod(end, base, RADII.stator * motorRadiusM) }]
    : parts;
}

function footPart(shape: AirframeShape, rotor: RotorShape, groundZ: number): Part {
  const base = moved(rotor.hub, rotor.axis, -shape.motorHeightM);
  const radiusM = shape.motorDiameterM / 2;
  const ground: NedVector = [base[0], base[1], groundZ];
  return {
    kind: 'trim',
    geometry: rod(base, ground, RADII.foot * radiusM, RADII.footEnd * radiusM),
  };
}

/** The rail and leg on one side: -1 for the left and 1 for the right. */
function skidParts(shape: AirframeShape, side: number, groundZ: number): readonly Part[] {
  const { body, armWidthM, frameMaterial } = shape;
  const [x, y, z] = body.center;
  const [length, width, height] = body.size;
  const railRadiusM = RAIL.radius * armWidthM;
  const railZ = groundZ - railRadiusM;
  const top: NedVector = [x, y + (side * width) / 2, z + height / 2];
  const foot: NedVector = [x, top[1] + side * RAIL.lean * (railZ - top[2]), railZ];
  const reach = (RAIL.length * length) / 2;
  const kind = frameMaterial === 'carbon-fiber' ? 'frame' : 'trim';
  return [
    { kind, geometry: rod(top, foot, armWidthM / 2) },
    { kind, geometry: rod([x - reach, foot[1], railZ], [x + reach, foot[1], railZ], railRadiusM) },
  ];
}

function gearParts(shape: AirframeShape, { kind, heightM }: LandingGear): readonly Part[] {
  const groundZ = shape.body.center[2] + shape.body.size[2] / 2 + heightM;
  return kind === 'feet'
    ? rotorsOf(shape).map((rotor) => footPart(shape, rotor, groundZ))
    : [-1, 1].flatMap((side) => skidParts(shape, side, groundZ));
}

/** The motor of an aircraft with wings: between its hub and the center of mass, whichever way it faces. */
function wingMotor(
  { motorDiameterM, motorHeightM }: AirframeShape,
  { hub, axis }: RotorShape,
): Part {
  const isAheadOfHub = dot(hub, axis) < 0;
  const end = moved(hub, axis, isAheadOfHub ? motorHeightM : -motorHeightM);
  return { kind: 'motor', geometry: rod(end, hub, motorDiameterM / 2) };
}

function wingedParts(shape: AirframeShape): readonly Part[] {
  const frame = [...fixedWings(shape), ...shape.fuselages.map(fuselageGeometry)];
  return [
    ...frame.map((geometry): Part => ({ kind: 'frame', geometry })),
    ...rotorsOf(shape).map((rotor) => wingMotor(shape, rotor)),
  ];
}

function rotorcraftParts(shape: AirframeShape): readonly Part[] {
  const { landingGear } = shape;
  return [
    ...bodyParts(shape),
    ...rotorsOf(shape).flatMap((rotor) => armParts(shape, rotor)),
    ...shape.propellers.flatMap(({ rotors, radiusM }) =>
      rotors.flatMap((rotor) => motorParts(shape, rotor, radiusM)),
    ),
    ...(landingGear === undefined ? [] : gearParts(shape, landingGear)),
  ];
}

/** The vehicle without what turns: one geometry for each kind of part it has. */
export function frameGeometries(shape: AirframeShape): ReadonlyMap<PartKind, BufferGeometry> {
  const { battery } = shape;
  const parts: readonly Part[] = [
    ...(hasWings(shape) ? wingedParts(shape) : rotorcraftParts(shape)),
    ...(battery === undefined ? [] : [{ kind: 'battery', geometry: block(battery) } as const]),
  ];
  const kinds = [...new Set(parts.map(({ kind }) => kind))];
  return new Map(
    kinds.map((kind) => {
      const same = parts.filter((part) => part.kind === kind);
      return [kind, mergeGeometries(same.map(({ geometry }) => geometry))];
    }),
  );
}
