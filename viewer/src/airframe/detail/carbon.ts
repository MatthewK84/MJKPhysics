/**
 * A development quadrotor's carbon-fiber body: two plates with the electronics between and on them, and
 * the battery hung on rails below.
 *
 * Its sizes are the Holybro X500 V2's, from the maker's CAD file, in millimeters about the middle of
 * the 144 mm body; another carbon-fiber frame gets them in proportion to its own body. The autopilot,
 * the GPS receiver and the radio are not in that file: their sizes are the makers', their places ours.
 */
import type { BufferGeometry } from 'three/webgpu';

import type { AirframeShape, Box } from '../shape.ts';
import { rod } from '../solids.ts';
import { Kit, inCorners } from './kit.ts';
import { fitting, framePart } from './parts.ts';
import type { Finishes, Part } from './parts.ts';
import { circle, wire } from './solids.ts';
import type { PlanPoint } from './solids.ts';

/** The width of the body the sizes below are of. */
const BODY_MM = 144;
const PLATE = { half: 72, cut: 51, thickness: 2, down: 15 } as const;
/** The screws that hold the arms' clamps, in one corner of a plate. */
const SCREWS: readonly PlanPoint[] = [
  [42.5, 58.1],
  [51, 66.6],
  [58.1, 42.5],
  [66.6, 51],
];
/** Holes that wires pass through, in one corner of a plate, and their radius. */
const HOLES: readonly PlanPoint[] = [
  [59, 10],
  [50, 30],
];
const HOLE_RADIUS = 5;
/** The two rails under the body. */
const RAIL = { radius: 5, length: 250, middle: 5, beside: 30, down: 24.7 } as const;
const MAST = { forward: -99, top: -88, foot: 42 } as const;

/** A square plate with its corners cut off. */
function outline(): readonly PlanPoint[] {
  const { half, cut } = PLATE;
  return [
    [half, cut],
    [cut, half],
    [-cut, half],
    [-half, cut],
    [-half, -cut],
    [-cut, -half],
    [cut, -half],
    [half, -cut],
  ];
}

function plates(kit: Kit, finishes: Finishes): readonly Part[] {
  const holes = inCorners(HOLES).map((hole) => circle(hole, HOLE_RADIUS));
  const { thickness, down } = PLATE;
  const sheets = [-down, down].map((at) =>
    kit.sheet({ outline: outline(), holes, down: at, thickness }),
  );
  const heads = inCorners(SCREWS).flatMap(([forward, right]) => [
    kit.post([forward, right, -down - thickness / 2], 1.8, 2.8, 8),
    kit.post([forward, right, down + thickness / 2 + 1.8], 1.8, 2.8, 8),
  ]);
  return [...sheets.map(framePart), ...fitting(finishes.steel, ...heads)];
}

/** What is between the plates: the power board, its chips and the battery's plug. */
function powerBoard(kit: Kit, finishes: Finishes): readonly Part[] {
  const chips = [-22, -8, 6].map((forward) => kit.box([forward, 6, 4], [9, 7, 2.4]));
  const battery = wire(
    [kit.at(-20, 14, 5), kit.at(-29, 36, 4), kit.at(-30, 47, 12), kit.at(-29, 47, 24)],
    kit.length(1.6),
  );
  const ground = wire(
    [kit.at(-16, 14, 5), kit.at(-24, 34, 4), kit.at(-24, 47, 12), kit.at(-26, 47, 24)],
    kit.length(1.6),
  );
  return [
    ...fitting(finishes.board, kit.box([-10, 0, 7], [55, 35, 1.6])),
    ...fitting(finishes.chip, ...chips),
    ...fitting(finishes.connector, kit.rounded([-29.5, 47, 22], [16, 9, 20], 1.5)),
    ...fitting(finishes.redWire, battery),
    ...fitting(finishes.blackWire, ground),
  ];
}

/** The autopilot on the top plate, its plugs, and the wires that leave it. */
function autopilot(kit: Kit, finishes: Finishes): readonly Part[] {
  const lid = PLATE.down + PLATE.thickness / 2;
  const plugs = [-32, -20, -8, 4, 16, 28].map((forward) =>
    kit.box([forward, 18.5, -lid - 13], [9, 5, 2.6]),
  );
  const wires = [-32, -20, 16, 28].map((forward) =>
    wire(
      [
        kit.at(forward, 20, -lid - 13),
        kit.at(forward, 27, -lid - 12),
        kit.at(forward + 2, 31, -lid - 5),
        kit.at(forward > 0 ? 59 : -59, 12, -lid + 6),
      ],
      kit.length(1),
    ),
  );
  return [
    ...fitting(finishes.rubber, kit.box([0, 0, -lid - 0.8], [60, 30, 1.6])),
    ...fitting(finishes.nylon, kit.rounded([0, 0, -lid - 7.8], [84.8, 44, 12.4], 4, 1)),
    ...fitting(finishes.label, kit.box([-2, -4, -lid - 14.05], [34, 14, 0.2])),
    ...fitting(finishes.gold, ...plugs),
    ...fitting(finishes.blackWire, ...wires),
    ...fitting(finishes.greenLamp, kit.box([37, -14, -lid - 14.1], [2.4, 2.4, 0.4])),
    ...fitting(finishes.blueLamp, kit.box([37, -9, -lid - 14.1], [2.4, 2.4, 0.4])),
  ];
}

/** The radio behind the autopilot, with its antenna. */
function radio(kit: Kit, finishes: Finishes): readonly Part[] {
  const lid = PLATE.down + PLATE.thickness / 2;
  return fitting(
    finishes.nylon,
    kit.rounded([-58, -2, -lid - 5.4], [28, 53, 10.7], 2),
    kit.post([-58, -36, -lid - 3], 12, 4.5),
    kit.post([-58, -36, -lid - 15], 92, 3.4),
  );
}

/** The satellite receiver on its mast behind the body, and the shelf that carries it. */
function receiver(kit: Kit, finishes: Finishes): readonly Part[] {
  const { forward, top, foot } = MAST;
  const shelf = kit.rounded([forward, 0, foot + 1], [65, 93, 2], 3, 0.3);
  const cable = wire(
    [
      kit.at(forward + 5, 2, top),
      kit.at(forward + 8, 4, -40),
      kit.at(forward + 14, 6, -24),
      kit.at(-59, 10, -14),
    ],
    kit.length(1.2),
  );
  return [
    framePart(shelf),
    framePart(rod(kit.at(forward, 0, foot), kit.at(forward, 0, top), kit.length(3))),
    ...fitting(
      finishes.nylon,
      kit.post([forward, 0, foot], 18.7, 9),
      kit.post([forward, 0, top], 3, 21, 24),
      kit.post([forward, 0, top - 3], 14.4, 25, 32),
    ),
    ...fitting(finishes.label, kit.box([forward + 14, 0, top - 17.5], [12, 2.6, 0.2])),
    ...fitting(finishes.blackWire, cable),
  ];
}

/** The rails under the body, their clips, and the hanger the battery lies in. */
function rails(kit: Kit, finishes: Finishes, battery: Box | undefined): readonly Part[] {
  const { radius, length, middle, beside, down } = RAIL;
  const tube = (side: number): BufferGeometry =>
    rod(
      kit.at(middle - 20 - length / 2, side * beside, down),
      kit.at(middle - 20 + length / 2, side * beside, down),
      kit.length(radius),
    );
  const clips = [-50, 50].flatMap((forward) =>
    [-1, 1].map((side) => kit.rounded([forward, side * beside, 23], [8, 16, 14], 2)),
  );
  const posts = [-35, 35].flatMap((forward) =>
    [-1, 1].map((side) => kit.rounded([forward, side * beside, 41.8], [9.5, 7, 37.5], 2)),
  );
  const tray =
    battery === undefined ? [] : [framePart(kit.rounded([0, 0, 61.5], [100, 66, 2], 4, 0.3))];
  return [
    ...[-1, 1].map((side) => framePart(tube(side))),
    ...fitting(finishes.nylon, ...clips, ...posts),
    ...tray,
  ];
}

/** Everything of a carbon-fiber body but its arms and what it stands on. */
export function carbonBody({ body, battery }: AirframeShape, finishes: Finishes): readonly Part[] {
  const kit = new Kit(body.center, (1000 * body.size[0]) / BODY_MM);
  return [
    ...plates(kit, finishes),
    ...powerBoard(kit, finishes),
    ...autopilot(kit, finishes),
    ...radio(kit, finishes),
    ...receiver(kit, finishes),
    ...rails(kit, finishes, battery),
  ];
}
