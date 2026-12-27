/** The parts of an airframe, and the finishes of the small ones. */
import type { BufferGeometry } from 'three/webgpu';
import { mergeGeometries } from 'three/addons/utils/BufferGeometryUtils.js';

import type { AirframeColors } from '../materials.ts';
import { finished, lamp, metal, molded } from './finish.ts';
import type { Finish } from './finish.ts';

/** What is drawn at once: the frame's own material, every small part, and the battery, which can come off. */
export type PartKind = 'frame' | 'fittings' | 'battery';

/** A part of the vehicle. */
export interface Part {
  readonly kind: PartKind;
  readonly geometry: BufferGeometry;
}

/** The brightness of a small light, in thousands of cd/m²: a millicandela or two from a square millimeter. */
const LAMP_GLOW = 60;

/** Every finish a small part can have. */
export interface Finishes {
  readonly nylon: Finish;
  readonly rubber: Finish;
  readonly mount: Finish;
  readonly bell: Finish;
  readonly steel: Finish;
  readonly copper: Finish;
  readonly gold: Finish;
  readonly chip: Finish;
  readonly board: Finish;
  readonly connector: Finish;
  readonly label: Finish;
  readonly battery: Finish;
  readonly redWire: Finish;
  readonly blackWire: Finish;
  readonly front: Finish;
  readonly redLamp: Finish;
  readonly greenLamp: Finish;
  readonly blueLamp: Finish;
}

export function finishesOf({ trim, motor, battery, front, detail }: AirframeColors): Finishes {
  return {
    nylon: molded(trim),
    rubber: molded(detail.rubber, 0.9),
    mount: molded(detail.mount, 0.45),
    bell: metal(motor, 0.4),
    steel: metal(detail.steel, 0.3),
    copper: metal(detail.copper, 0.35),
    gold: metal(detail.gold, 0.25),
    chip: molded(detail.rubber, 0.55),
    board: molded(detail.board, 0.35),
    connector: molded(detail.connector, 0.4),
    label: molded(detail.label, 0.6),
    battery: molded(battery, 0.3),
    redWire: molded(detail.redWire, 0.45),
    blackWire: molded(detail.rubber, 0.45),
    front: molded(front),
    redLamp: lamp(detail.redLamp, LAMP_GLOW),
    greenLamp: lamp(detail.greenLamp, LAMP_GLOW),
    blueLamp: lamp(detail.blueLamp, LAMP_GLOW),
  };
}

/** A part of the frame's own material. */
export function framePart(geometry: BufferGeometry): Part {
  return { kind: 'frame', geometry };
}

/** A small part with a finish of its own. */
export function fitting(finish: Finish, ...geometries: readonly BufferGeometry[]): readonly Part[] {
  return geometries.map((geometry) => ({
    kind: 'fittings',
    geometry: finished(geometry, finish),
  }));
}

/** One geometry for each kind of part there is. */
export function mergedParts(parts: readonly Part[]): ReadonlyMap<PartKind, BufferGeometry> {
  const kinds = [...new Set(parts.map(({ kind }) => kind))];
  return new Map(
    kinds.map((kind) => {
      const same = parts.filter((part) => part.kind === kind);
      return [kind, mergeGeometries(same.map(({ geometry }) => geometry))];
    }),
  );
}
