/** What holds the motors, and what the vehicle stands on. */
import type { BufferGeometry } from 'three/webgpu';

import type { NedVector } from '../../frames.ts';
import { rotorsOf } from '../shape.ts';
import type { AirframeShape, LandingGear, RotorShape } from '../shape.ts';
import { between, rod } from '../solids.ts';
import { moved } from '../vectors.ts';
import type { ArmEnds } from './molded.ts';
import { fitting, framePart } from './parts.ts';
import type { Finishes, Part } from './parts.ts';
import { drum, placedAlong, roundedBlock, wire } from './solids.ts';

const UP: NedVector = [0, 0, -1];
/** The band on each front arm: where it is along the arm, and its size over the arm's. */
const BAND = { from: 0.62, to: 0.72, over: 1.1 } as const;
/** Radii over the motor's: the cup at the end of the arm, and a foot at its top and its end. */
const RADII = { cup: 1.45, foot: 0.75, footEnd: 0.4 } as const;
/** Rails over the body's length, their radius over the arms' width, and how far legs lean out. */
const RAIL = { length: 1.7, radius: 0.32, lean: 0.45, sleeve: 0.55 } as const;

/** The cup and the sleeve at the end of the arm, the post up to the motor, and the motor's wires. */
export function motorMount(
  shape: AirframeShape,
  rotor: RotorShape,
  { heightM, endOf }: ArmEnds,
  finishes: Finishes,
): readonly Part[] {
  const { body, motorDiameterM, motorHeightM, armWidthM } = shape;
  const end = endOf(rotor);
  const radiusM = motorDiameterM / 2;
  const base = moved(rotor.hub, rotor.axis, -motorHeightM);
  const cup = moved(end, rotor.axis, -0.7 * heightM);
  const inner = between(body.center, end, 0.84);
  const sleeve = placedAlong(
    roundedBlock(
      { center: [0, 0, 0], size: [2 * radiusM, 1.35 * armWidthM, 1.3 * heightM] },
      0.2 * radiusM,
      0.1 * radiusM,
    ),
    inner,
    end,
  );
  const stands = rotor.axis[2] < 0 && base[2] < end[2] - 0.7 * heightM;
  const post = stands ? [rod(end, base, 1.05 * radiusM, 0.92 * radiusM)] : [];
  const wires = [-1, 0, 1].map((side) => {
    const beside: NedVector = [end[1] * side * 0.012, -end[0] * side * 0.012, 0];
    const by = (place: NedVector): NedVector => moved(place, beside, 1);
    return wire(
      [
        by(moved(between(body.center, end, 0.95), UP, 0.9 * (end[2] - base[2]))),
        by(moved(between(body.center, end, 0.85), UP, 0.8 * heightM)),
        by(moved(between(body.center, end, 0.76), UP, 0.52 * heightM)),
        by(moved(between(body.center, end, 0.5), UP, 0.5 * heightM)),
      ],
      0.045 * radiusM * 2,
    );
  });
  return [
    ...fitting(
      finishes.nylon,
      drum(cup, rotor.axis, 1.4 * heightM, RADII.cup * radiusM),
      sleeve,
      ...post,
    ),
    ...fitting(finishes.blackWire, ...wires),
  ];
}

/** The yellow band on the arm of a rotor in front. */
export function frontBand(
  shape: AirframeShape,
  rotor: RotorShape,
  { heightM, endOf }: ArmEnds,
  finishes: Finishes,
): readonly Part[] {
  const { armWidthM, body, frameMaterial } = shape;
  if (rotor.hub[0] <= body.center[0]) {
    return [];
  }
  const end = endOf(rotor);
  const [from, to] = [between(body.center, end, BAND.from), between(body.center, end, BAND.to)];
  const length = Math.hypot(...moved(to, from, -1));
  const band: BufferGeometry =
    frameMaterial === 'carbon-fiber'
      ? rod(from, to, (BAND.over * armWidthM) / 2)
      : placedAlong(
          roundedBlock(
            { center: [length / 2, 0, 0], size: [length, 1.18 * armWidthM, BAND.over * heightM] },
            0.1 * length,
          ),
          from,
          to,
        );
  return fitting(finishes.front, band);
}

function foot(
  { motorHeightM, motorDiameterM }: AirframeShape,
  { hub, axis }: RotorShape,
  groundZ: number,
): BufferGeometry {
  const base = moved(hub, axis, -motorHeightM);
  const radiusM = motorDiameterM / 2;
  return rod(base, [base[0], base[1], groundZ], RADII.foot * radiusM, RADII.footEnd * radiusM);
}

/** The leg on one side, its socket, and its rail in foam sleeves: -1 for the left and 1 for the right. */
function skid(
  shape: AirframeShape,
  side: number,
  groundZ: number,
  finishes: Finishes,
): readonly Part[] {
  const { body, armWidthM, frameMaterial } = shape;
  const [x, y, z] = body.center;
  const [length, width, height] = body.size;
  const sleeveM = RAIL.sleeve * armWidthM;
  const railZ = groundZ - sleeveM;
  const top: NedVector = [x, y + (side * width) / 2, z + height / 2];
  const low: NedVector = [x, top[1] + side * RAIL.lean * (railZ - top[2]), railZ];
  const along = (ahead: number): NedVector => [x + ahead * length, low[1], railZ];
  const reach = RAIL.length / 2;
  const tubes = [
    rod(top, low, armWidthM / 2),
    rod(along(-reach), along(reach), RAIL.radius * armWidthM),
  ];
  const isCarbon = frameMaterial === 'carbon-fiber';
  return [
    ...(isCarbon ? tubes.map(framePart) : fitting(finishes.nylon, ...tubes)),
    ...fitting(
      finishes.nylon,
      rod(moved(top, UP, 0.2 * armWidthM), between(top, low, 0.14), 0.72 * armWidthM),
      rod(between(top, low, 0.9), low, 0.66 * armWidthM, 0.54 * armWidthM),
      rod(along(-0.14), along(0.14), 0.5 * armWidthM),
    ),
    ...fitting(
      finishes.rubber,
      rod(along(-0.8 * reach), along(-0.25 * reach), sleeveM),
      rod(along(0.25 * reach), along(0.8 * reach), sleeveM),
    ),
  ];
}

/** What the vehicle stands on. */
export function landingGear(
  shape: AirframeShape,
  { kind, heightM }: LandingGear,
  finishes: Finishes,
): readonly Part[] {
  const groundZ = shape.body.center[2] + shape.body.size[2] / 2 + heightM;
  return kind === 'feet'
    ? fitting(finishes.nylon, ...rotorsOf(shape).map((rotor) => foot(shape, rotor, groundZ)))
    : [-1, 1].flatMap((side) => skid(shape, side, groundZ, finishes));
}
