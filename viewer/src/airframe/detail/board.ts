/**
 * A palm-size quadrotor that is its own circuit board, like the Bitcraze Crazyflie 2.1.
 *
 * The board's outline, the rows of pins and the chip between them are measured from the drawing in that
 * aircraft's datasheet, in millimeters about its middle. The datasheet gives no other part's size or
 * color, so the holder over the battery, the motor mounts and the lamps are estimates.
 */
import type { NedVector } from '../../frames.ts';
import { rotorsOf } from '../shape.ts';
import type { AirframeShape, RotorShape } from '../shape.ts';
import { rod } from '../solids.ts';
import { moved } from '../vectors.ts';
import { Kit } from './kit.ts';
import { fitting, framePart } from './parts.ts';
import type { Finishes, Part } from './parts.ts';
import { drum, wire } from './solids.ts';
import type { PlanPoint } from './solids.ts';

/** From the middle to each motor, forward and to the right. */
const HUB_MM = 32.5;
/** The right half of the board's edge, front to back. */
const EDGE: readonly PlanPoint[] = [
  [17.9, 0.6],
  [17.5, 1.1],
  [15.6, 1.3],
  [14.6, 3],
  [14.6, 7.7],
  [15.6, 10.5],
  [16.5, 12.5],
  [18.5, 15.7],
  [20.4, 18.2],
  [23.4, 21.1],
  [28.2, 26],
  [28.7, 26.8],
  [28.2, 27.9],
  [27.3, 28.7],
  [26.3, 28.4],
  [20.4, 22.6],
  [17.5, 19.8],
  [15.6, 18.3],
  [12.7, 16.5],
  [9.7, 15.2],
  [6.8, 14.3],
  [3.9, 13.7],
  [1.9, 14.3],
  [1, 16.2],
  [-1, 16.2],
  [-1.9, 14.3],
  [-3.9, 13.7],
  [-6.8, 14.3],
  [-9.7, 15.2],
  [-12.7, 16.5],
  [-15.6, 18.3],
  [-17.5, 19.8],
  [-20.4, 22.6],
  [-26.3, 28.4],
  [-27.3, 28.7],
  [-28.2, 27.9],
  [-28.7, 26.8],
  [-28.2, 26],
  [-23.4, 21.1],
  [-20.4, 18.2],
  [-18.5, 15.7],
  [-16.5, 12.5],
  [-15.6, 10.5],
  [-15.6, 8.7],
  [-17.1, 7],
];
/** The two rows of pins that hold the battery and the decks. */
const PINS = { count: 10, pitch: 2, beside: 10.9, top: -13 } as const;

/** How far `rotor` is from its place in a square X of `reach`, seen from above. */
function strays({ hub }: RotorShape, [x, y]: NedVector, reach: number): boolean {
  const off = Math.hypot(Math.abs(hub[0] - x) - reach, Math.abs(hub[1] - y) - reach);
  return off > 0.02 * reach;
}

/** True if the rotors are where the board's four arms reach. */
export function fitsBoard(shape: AirframeShape): boolean {
  const { center } = shape.body;
  const rotors = rotorsOf(shape);
  const first = rotors[0];
  if (shape.frameMaterial !== 'circuit-board' || first === undefined || rotors.length !== 4) {
    return false;
  }
  const reach = Math.abs(first.hub[0] - center[0]);
  return reach > 0 && !rotors.some((rotor) => strays(rotor, center, reach));
}

function boards(kit: Kit, thickness: number): readonly Part[] {
  const left = EDGE.map(([forward, right]): PlanPoint => [forward, -right]).reverse();
  const outline = [...EDGE, ...left];
  return [
    framePart(kit.sheet({ outline, holes: [], down: 0, thickness })),
    framePart(kit.rounded([0, 0, -9.4], [24, 27, 1], 3, 0.1)),
  ];
}

/** The rows of pins, through the board and up to the holder over the battery. */
function pins(kit: Kit, finishes: Finishes): readonly Part[] {
  const places = Array.from(
    { length: PINS.count },
    (_, pin) => PINS.pitch * (pin - (PINS.count - 1) / 2),
  );
  const { beside, top } = PINS;
  const rows = [-beside, beside].flatMap((right) => [
    kit.box([0, right, -1.9], [20.4, 2, 2]),
    kit.box([0, right, -10.9], [20.4, 2, 2]),
  ]);
  const posts = [-beside, beside].flatMap((right) =>
    places.map((forward) => kit.box([forward, right, top / 2 + 1], [0.5, 0.5, 3 - top])),
  );
  return [...fitting(finishes.chip, ...rows), ...fitting(finishes.gold, ...posts)];
}

/** Chips on both sides, the plug at the back, the button in front, and the lamps on the arms. */
function components(kit: Kit, finishes: Finishes): readonly Part[] {
  const chips = [
    kit.box([0.7, 3.9, -1.2], [6, 6, 0.8]),
    kit.box([1, -5, -1.1], [3, 4.5, 0.7]),
    kit.box([-9, 3, -1.1], [2.9, 1.6, 0.8]),
    kit.box([0, 0, 1.5], [10, 10, 1.4]),
    kit.box([9, 4, 1.2], [3, 3, 0.9]),
    kit.box([-9, -5, 1.2], [3, 4, 0.9]),
  ];
  const lamp = (ahead: number, beside: number): ReturnType<Kit['box']> =>
    kit.box([ahead * 17.6, beside * 17.6, -1.1], [1.2, 1.6, 0.6]);
  return [
    ...fitting(finishes.chip, ...chips),
    ...fitting(
      finishes.steel,
      kit.box([-14.6, 0, 2], [5.4, 7.5, 2.4]),
      kit.box([11.8, 8, -1.3], [3, 4, 1]),
    ),
    ...fitting(finishes.redLamp, lamp(1, -1)),
    ...fitting(finishes.greenLamp, lamp(1, 1)),
    ...fitting(finishes.blueLamp, lamp(-1, -1), lamp(-1, 1)),
  ];
}

/** The clip at the end of an arm: a sleeve around the motor, and the foot under it. */
function mount(
  { motorDiameterM, motorHeightM }: AirframeShape,
  { hub, axis }: RotorShape,
  kit: Kit,
  finishes: Finishes,
  groundZ: number,
): readonly Part[] {
  const radiusM = motorDiameterM / 2;
  const sleeve = moved(hub, axis, -0.95 * motorHeightM);
  const [x, y] = [Math.sign(hub[0]), Math.sign(hub[1])];
  const arm = kit.at(x * 24.5, y * 24.5, 0);
  const foot: NedVector = [hub[0], hub[1], groundZ];
  const twist = [-1, 1].map((side) =>
    wire(
      [
        moved(hub, axis, -0.98 * motorHeightM),
        kit.at(x * 29 + side * 0.5, y * 29 - side * 0.5, 6),
        kit.at(x * 24 - side * 0.5, y * 24 + side * 0.5, 1.6),
        kit.at(x * 16 + side * 0.5, y * 16 - side * 0.5, 1.2),
      ],
      kit.length(0.45),
    ),
  );
  return [
    ...fitting(
      finishes.mount,
      drum(sleeve, axis, 0.5 * motorHeightM, 1.18 * radiusM),
      rod(arm, kit.at(x * 31, y * 31, 0), kit.length(2.6)),
      rod(sleeve, foot, 0.42 * radiusM, 0.24 * radiusM),
    ),
    ...twist.flatMap((one, place) =>
      fitting(place === 0 ? finishes.redWire : finishes.blackWire, one),
    ),
  ];
}

/** The board and everything on it but the battery; its arms, which are part of it, and its feet. */
export function boardBody(shape: AirframeShape, finishes: Finishes): readonly Part[] {
  const { body, landingGear } = shape;
  const rotors = rotorsOf(shape);
  const reach = Math.abs((rotors[0]?.hub[0] ?? 0) - body.center[0]);
  const scale = (1000 * reach) / HUB_MM;
  const kit = new Kit(body.center, scale);
  const under = body.center[2] + body.size[2] / 2;
  const groundZ = under + (landingGear?.heightM ?? 0);
  return [
    ...boards(kit, (1000 * body.size[2]) / scale),
    ...pins(kit, finishes),
    ...components(kit, finishes),
    ...rotors.flatMap((rotor) => mount(shape, rotor, kit, finishes, groundZ)),
  ];
}
