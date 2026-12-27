/**
 * A quadrotor with a molded body: a rounded shell with a lid, tapered arms and lamps, for frames that
 * are neither carbon plates nor a circuit board. Its sizes are over the body's and the arms', which the
 * airframe file gives; the rest is made up, as the example quadrotor is.
 */
import type { BufferGeometry } from 'three/webgpu';

import type { NedVector } from '../../frames.ts';
import { rotorsOf } from '../shape.ts';
import type { AirframeShape, RotorShape } from '../shape.ts';
import { between, block, rod } from '../solids.ts';
import { moved } from '../vectors.ts';
import { fitting, framePart } from './parts.ts';
import type { Finishes, Part } from './parts.ts';
import { drum, placedAlong, plate, roundedBlock } from './solids.ts';

const UP: NedVector = [0, 0, -1];
/** The body's rounded corners over its width, and its broken edges over its height. */
const SHELL = { corner: 0.22, edge: 0.14 } as const;
/** The lid over the body's length, width and height. */
const LID = { length: 0.72, width: 0.62, height: 0.34 } as const;
/** An arm's width at the body and at the motor, over its middle's. */
const TAPER = { inner: 1.35, outer: 0.95 } as const;

/** The parts of the shell, the seam where its halves meet, and the lid with its screws. */
function shell({ body }: AirframeShape, finishes: Finishes): readonly Part[] {
  const [length, width, height] = body.size;
  const [x, y, z] = body.center;
  const corner = SHELL.corner * width;
  const lidM = LID.height * height;
  const lid = roundedBlock(
    {
      center: [x, y, z - height / 2 - lidM / 2],
      size: [LID.length * length, LID.width * width, lidM],
    },
    0.7 * corner,
    0.3 * lidM,
  );
  const seam = roundedBlock(
    { center: body.center, size: [1.012 * length, 1.012 * width, 0.05 * height] },
    corner,
  );
  const screws = [-1, 1].flatMap((ahead) =>
    [-1, 1].map((beside) =>
      drum(
        [x + ahead * 0.41 * length, y + beside * 0.36 * width, z - height / 2],
        UP,
        0.03 * height,
        0.02 * width,
        10,
      ),
    ),
  );
  return [
    framePart(roundedBlock(body, corner, SHELL.edge * height)),
    ...fitting(finishes.nylon, lid, seam),
    ...fitting(finishes.steel, ...screws),
  ];
}

/** The camera in front, the slots that let air in, and the plug at the back. */
function openings({ body }: AirframeShape, finishes: Finishes): readonly Part[] {
  const [length, width, height] = body.size;
  const [x, y, z] = body.center;
  const front = x + length / 2;
  const slots = [-1, 1].flatMap((side) =>
    [-0.12, -0.04, 0.04, 0.12].map((ahead) =>
      block({
        center: [x + ahead * length, y + (side * width) / 2, z - 0.2 * height],
        size: [0.03 * length, 0.02 * width, 0.22 * height],
      }),
    ),
  );
  return [
    ...fitting(
      finishes.nylon,
      drum([front - 0.02 * length, y, z - 0.12 * height], [1, 0, 0], 0.07 * length, 0.24 * height),
    ),
    ...fitting(
      finishes.rubber,
      drum([front, y, z - 0.12 * height], [1, 0, 0], 0.055 * length, 0.17 * height),
      ...slots,
    ),
    ...fitting(
      finishes.connector,
      block({
        center: [x - length / 2, y, z + 0.1 * height],
        size: [0.1 * length, 0.16 * width, 0.24 * height],
      }),
    ),
  ];
}

/** An arm that narrows toward its motor, flat side up. */
function arm({ body, armWidthM }: AirframeShape, end: NedVector, heightM: number): BufferGeometry {
  const length = Math.hypot(...moved(end, body.center, -1));
  const [inner, outer] = [(TAPER.inner * armWidthM) / 2, (TAPER.outer * armWidthM) / 2];
  const flat = plate({
    outline: [
      [0, inner],
      [0, -inner],
      [length, -outer],
      [length, outer],
    ],
    down: 0,
    thicknessM: heightM,
    edgeM: 0.18 * heightM,
  });
  return placedAlong(flat, body.center, end);
}

/** The lamp under the end of an arm: green in front and red behind, to see which way it faces. */
function armLamp(
  { body, armWidthM }: AirframeShape,
  { hub }: RotorShape,
  end: NedVector,
  heightM: number,
  finishes: Finishes,
): readonly Part[] {
  const [x, y, z] = between(body.center, end, 0.86);
  const finish = hub[0] > body.center[0] ? finishes.greenLamp : finishes.redLamp;
  return fitting(
    finish,
    block({
      center: [x, y, z + heightM / 2],
      size: [0.35 * armWidthM, 0.35 * armWidthM, 0.12 * heightM],
    }),
  );
}

/** Where each rotor's arm ends, and how thick it is. */
export interface ArmEnds {
  readonly heightM: number;
  readonly endOf: (rotor: RotorShape) => NedVector;
}

/** The body and arms of a molded frame. */
export function moldedBody(
  shape: AirframeShape,
  { heightM, endOf }: ArmEnds,
  finishes: Finishes,
): readonly Part[] {
  const arms = rotorsOf(shape).flatMap((rotor) => {
    const end = endOf(rotor);
    const screws = [0.3, 0.38].map((share) => {
      const at = between(shape.body.center, end, share);
      return rod(at, moved(at, UP, 0.52 * heightM), 0.12 * shape.armWidthM);
    });
    return [
      framePart(arm(shape, end, heightM)),
      ...fitting(finishes.steel, ...screws),
      ...armLamp(shape, rotor, end, heightM, finishes),
    ];
  });
  return [...shell(shape, finishes), ...openings(shape, finishes), ...arms];
}
