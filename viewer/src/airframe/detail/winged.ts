/**
 * What an aircraft with wings carries on its skin: seams, hatch, servos, lamps, sensors and antennas, and
 * the engine or motor behind it.
 *
 * Its wings and fuselages are the airframe file's. These parts are not in the file, and no maker gives
 * their sizes: they are estimates, placed over the length of the fuselage and the span and chord of a wing.
 */
import type { BufferGeometry } from 'three/webgpu';

import type { NedVector } from '../../frames.ts';
import type { AirframeShape, CrossSection, RotorShape, SectionPoint, WingShape } from '../shape.ts';
import { rod } from '../solids.ts';
import { dot, moved } from '../vectors.ts';
import { outrunner } from './motor.ts';
import { fitting } from './parts.ts';
import type { Finishes, Part } from './parts.ts';
import {
  heightAt,
  mainFuselage,
  mainStrip,
  onSkin,
  onStrip,
  sectionAt,
  tipStrip,
} from './places.ts';
import type { SkinPlace } from './places.ts';
import { drum, turnedPart, wire } from './solids.ts';

type Fuselage = readonly CrossSection[];

const UP: NedVector = [0, 0, -1];
const AHEAD: NedVector = [1, 0, 0];
const SEAM_M = 0.0012;
/** The hatch on top: from where to where along the fuselage, and how far down each side. */
const HATCH = { from: 0.2, to: 0.62, sideRad: 0.75 } as const;
/** Points of a seam between two of its corners. */
const SEAM_POINTS = 6;
/** Seams around the fuselage where its pieces meet, along it. */
const JOINTS = [0.12, 0.8] as const;
const PITOT = { out: 0.6, lengthM: 0.11, radiusM: 0.0022 } as const;

/** Points from `one` place on the skin to `other`, along it. */
function along(one: SkinPlace, other: SkinPlace): readonly SkinPlace[] {
  return Array.from({ length: SEAM_POINTS }, (_, point): SkinPlace => {
    const share = point / SEAM_POINTS;
    return {
      along: one.along + share * (other.along - one.along),
      aroundRad: one.aroundRad + share * (other.aroundRad - one.aroundRad),
    };
  });
}

/** The gap around the hatch. */
function hatchSeam(fuselage: Fuselage): BufferGeometry {
  const { from, to, sideRad } = HATCH;
  const corners: readonly SkinPlace[] = [
    { along: from, aroundRad: -sideRad },
    { along: to, aroundRad: -sideRad },
    { along: to, aroundRad: sideRad },
    { along: from, aroundRad: sideRad },
  ];
  const places = corners.flatMap((corner, at) =>
    along(corner, corners[(at + 1) % corners.length] ?? corner),
  );
  const line = [...places, ...places.slice(0, 1)].map((place) => onSkin(fuselage, place));
  return wire(line, SEAM_M);
}

/** The gap around the fuselage at `at`. */
function joint(fuselage: Fuselage, at: number): BufferGeometry {
  const line = Array.from({ length: 25 }, (_, point) =>
    onSkin(fuselage, { along: at, aroundRad: (2 * Math.PI * point) / 24 }),
  );
  return wire(line, 0.7 * SEAM_M);
}

/** The hatch with its two latches, and the joints of the fuselage. */
function seams(fuselage: Fuselage, finishes: Finishes): readonly Part[] {
  const latches = [0.3, 0.7].map((share) => {
    const at = HATCH.from + share * (HATCH.to - HATCH.from);
    return drum(onSkin(fuselage, { along: at, aroundRad: 0 }, -0.001), UP, 0.003, 0.006, 12);
  });
  return [
    ...fitting(finishes.rubber, hatchSeam(fuselage), ...JOINTS.map((at) => joint(fuselage, at))),
    ...fitting(finishes.steel, ...latches),
  ];
}

/** A camera that looks ahead through the nose of a foam aircraft. */
function noseCamera(fuselage: Fuselage, finishes: Finishes): readonly Part[] {
  const nose = fuselage[0];
  if (nose === undefined) {
    return [];
  }
  const size = Math.min(nose.widthM, nose.heightM);
  return [
    ...fitting(finishes.nylon, drum(nose.center, AHEAD, 0.006, 0.46 * size)),
    ...fitting(finishes.rubber, drum(moved(nose.center, AHEAD, 0.006), AHEAD, 0.006, 0.32 * size)),
  ];
}

/** A camera that turns in a ball under the nose, as on an aircraft for long flights. */
function ballCamera(fuselage: Fuselage, finishes: Finishes): readonly Part[] {
  const section = sectionAt(fuselage, 0.2);
  if (section === undefined) {
    return [];
  }
  const radius = 0.24 * section.widthM;
  const top = moved(section.center, UP, 0.12 * radius - section.heightM / 2);
  const middle = moved(top, UP, -0.75 * radius);
  const rings = Array.from({ length: 9 }, (_, ring): readonly [number, number] => {
    const angle = (Math.PI * ring) / 8;
    return [-radius * Math.cos(angle), radius * Math.sin(angle)];
  });
  const look: NedVector = [Math.cos(0.5), 0, Math.sin(0.5)];
  return [
    ...fitting(
      finishes.nylon,
      drum(moved(top, UP, -0.35 * radius), UP, 0.6 * radius, 1.12 * radius),
      turnedPart(middle, UP, rings, 24),
    ),
    ...fitting(
      finishes.rubber,
      drum(moved(middle, look, 0.8 * radius), look, 0.24 * radius, 0.42 * radius),
    ),
  ];
}

/** Antennas on top, behind the hatch. */
function antennas(fuselage: Fuselage, finishes: Finishes): readonly Part[] {
  const stubs = [-0.35, 0.35].map((aroundRad) => {
    const foot = onSkin(fuselage, { along: 0.7, aroundRad }, -0.004);
    const top = moved(moved(foot, UP, 0.085), [-1, 0, 0], 0.03);
    return rod(foot, top, 0.0035, 0.002);
  });
  const receiver = onSkin(fuselage, { along: 0.15, aroundRad: 0 }, -0.004);
  return [
    ...fitting(finishes.rubber, ...stubs),
    ...fitting(finishes.label, drum(receiver, UP, 0.012, 0.02, 24)),
  ];
}

/** Where a wing's pieces meet, all around its section, and the hinge line above and below each surface. */
function wingSeams({ section, strips }: WingShape, finishes: Finishes): readonly Part[] {
  const joints = strips
    .slice(1)
    .map((strip) => wire([...section.map((point) => onStrip(strip, 0, point))], SEAM_M));
  const hinges = strips.flatMap((strip) => {
    const { flap } = strip;
    return flap === undefined
      ? []
      : [true, false].map((isUpper) => {
          const point: SectionPoint = [flap.hinge, heightAt(section, flap.hinge, isUpper)];
          return rod(onStrip(strip, 0, point), onStrip(strip, 1, point), 0.8 * SEAM_M);
        });
  });
  const lines = [...joints, ...hinges];
  return lines.length === 0 ? [] : fitting(finishes.rubber, ...lines);
}

/** The servo under each control surface, with its arm and rod. */
function servos({ section, strips }: WingShape, finishes: Finishes): readonly Part[] {
  return strips.flatMap((strip) => {
    if (strip.flap === undefined) {
      return [];
    }
    const { hinge } = strip.flap;
    const under = (aft: number, down: number): NedVector => {
      const place = onStrip(strip, 0.3, [aft, heightAt(section, aft, false)]);
      const inside = onStrip(strip, 0.3, [aft, 0]);
      const out = moved(place, inside, -1);
      const length = Math.hypot(...out);
      return length === 0 ? place : moved(place, out, down / length);
    };
    const ahead = hinge - 0.28;
    return [
      ...fitting(
        finishes.nylon,
        rod(under(ahead - 0.04, 0.002), under(ahead + 0.08, 0.002), 0.009),
        rod(under(ahead + 0.04, 0), under(ahead + 0.04, 0.02), 0.0025),
        rod(under(hinge - 0.02, -0.002), under(hinge - 0.02, 0.018), 0.0025),
      ),
      ...fitting(
        finishes.steel,
        rod(under(ahead + 0.04, 0.018), under(hinge - 0.02, 0.016), 0.0011),
      ),
    ];
  });
}

/** Red on the left tip and green on the right, as every aircraft has them. */
function tipLamps(shape: AirframeShape, finishes: Finishes): readonly Part[] {
  return [-1, 1].flatMap((side) => {
    const strip = tipStrip(shape, side);
    if (strip === undefined) {
      return [];
    }
    const [front, back] = [onStrip(strip, 0.97, [0.03, 0]), onStrip(strip, 0.97, [0.18, 0])];
    const finish = side < 0 ? finishes.redLamp : finishes.greenLamp;
    return fitting(finish, rod(front, back, 0.006, 0.004));
  });
}

/** The tube that measures the airspeed, ahead of the right wing. */
function pitotTube(shape: AirframeShape, finishes: Finishes): readonly Part[] {
  const strip = mainStrip(shape);
  if (strip === undefined) {
    return [];
  }
  const { out, lengthM, radiusM } = PITOT;
  const foot = onStrip(strip, out, [0.03, 0]);
  return [
    ...fitting(finishes.steel, rod(foot, moved(foot, AHEAD, lengthM), radiusM)),
    ...fitting(finishes.nylon, rod(foot, moved(foot, AHEAD, 0.03), 2 * radiusM, 1.2 * radiusM)),
  ];
}

/** Where a pushing or a pulling propeller's engine is: from the hub toward the center of mass. */
function inward({ hub, axis }: RotorShape): NedVector {
  return dot(hub, axis) < 0 ? axis : [-axis[0], -axis[1], -axis[2]];
}

/** A small piston engine: its case, a cylinder with fins on each side, and the exhaust. */
function engine(shape: AirframeShape, rotor: RotorShape, finishes: Finishes): readonly Part[] {
  const { motorDiameterM, motorHeightM } = shape;
  const [radius, back] = [motorDiameterM / 2, inward(rotor)];
  const middle = moved(rotor.hub, back, 0.55 * motorHeightM);
  const cylinders = [-1, 1].flatMap((side) => {
    const out: NedVector = [0, side, 0];
    const fins = Array.from({ length: 6 }, (_, fin) =>
      drum(moved(middle, out, (0.95 + 0.17 * fin) * radius), out, 0.07 * radius, 0.62 * radius, 20),
    );
    return [drum(middle, out, 1.95 * radius, 0.42 * radius, 16), ...fins];
  });
  const below = (forward: number, down: number): NedVector =>
    moved(moved(middle, back, forward * radius), UP, -down * radius);
  return [
    ...fitting(finishes.bell, drum(rotor.hub, back, motorHeightM, 0.6 * radius), ...cylinders),
    ...fitting(
      finishes.steel,
      rod(below(-0.5, 1.15), below(1.6, 1.25), 0.3 * radius, 0.22 * radius),
    ),
    ...fitting(finishes.nylon, drum(moved(rotor.hub, back, motorHeightM), back, 0.012, radius)),
  ];
}

/** An electric motor on its plate. */
function electricMotor(
  shape: AirframeShape,
  rotor: RotorShape,
  propellerRadiusM: number,
  finishes: Finishes,
): readonly Part[] {
  const { motorDiameterM, motorHeightM } = shape;
  const back = inward(rotor);
  const facing: RotorShape = { ...rotor, axis: [-back[0], -back[1], -back[2]] };
  const plate = moved(rotor.hub, back, motorHeightM);
  const size = {
    rotor: facing,
    radiusM: motorDiameterM / 2,
    heightM: motorHeightM,
    propellerRadiusM,
  };
  return [
    ...outrunner(size, finishes),
    ...fitting(finishes.connector, drum(plate, back, 0.005, 0.62 * motorDiameterM)),
  ];
}

/** The place beneath the wing where a skid of tape protects the belly. */
function bellySkid(fuselage: Fuselage, finishes: Finishes): readonly Part[] {
  const line = [0.25, 0.4, 0.55, 0.7].map((at) =>
    onSkin(fuselage, { along: at, aroundRad: Math.PI }, -0.0005),
  );
  return fitting(finishes.rubber, wire(line, 0.004));
}

/** Everything on an aircraft with wings but its wings, fuselages and battery. */
export function wingedDetails(shape: AirframeShape, finishes: Finishes): readonly Part[] {
  const fuselage = mainFuselage(shape);
  const isFoam = shape.frameMaterial === 'foam';
  const motors = shape.propellers.flatMap(({ rotors, radiusM }) =>
    rotors.flatMap((rotor) =>
      isFoam ? electricMotor(shape, rotor, radiusM, finishes) : engine(shape, rotor, finishes),
    ),
  );
  const onFuselage =
    fuselage === undefined
      ? []
      : [
          ...seams(fuselage, finishes),
          ...antennas(fuselage, finishes),
          ...bellySkid(fuselage, finishes),
          ...(isFoam ? noseCamera(fuselage, finishes) : ballCamera(fuselage, finishes)),
        ];
  return [
    ...motors,
    ...onFuselage,
    ...shape.wings.flatMap((wing) => [...wingSeams(wing, finishes), ...servos(wing, finishes)]),
    ...tipLamps(shape, finishes),
    ...pitotTube(shape, finishes),
  ];
}
