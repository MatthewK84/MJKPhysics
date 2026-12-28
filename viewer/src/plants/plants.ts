/** What grows around a flight, and the air that moves it (#63). */
import { Group } from 'three/webgpu';
import type { Color, PerspectiveCamera } from 'three/webgpu';

import type { AirframeShape } from '../airframe/shape.ts';
import { turned } from '../airframe/vectors.ts';
import type { MapVector } from '../downwash/wash.ts';
import { washOf } from '../downwash/wash.ts';
import type { Wash } from '../downwash/wash.ts';
import type { Ground } from '../ground/ground.ts';
import type { Pose } from '../interpolate.ts';
import type { GroundHeight } from '../terrain/land.ts';
import { FlowNodes } from './flow-nodes.ts';
import { STILL_AIR, flowOf } from './flow.ts';
import type { Wind } from './flow.ts';
import { Grass } from './grass.ts';
import type { GrassQuality } from './grass.ts';

/** The air that the rotors of an aircraft of `shape` at `pose` drive over the ground. */
export function washUnder(shape: AirframeShape, pose: Pose, groundM: GroundHeight): Wash {
  const { attitude, position, air } = pose;
  const [north, east, down] = position;
  let [pushN, areaM2] = [0, 0];
  for (const { radiusM, rotors } of shape.propellers) {
    for (const { index, axis } of rotors) {
      const thrustN = air.thrustsN[index] ?? Number.NaN;
      // Thrust points away from the air it drives: up is less than 0.
      const upN = -turned(attitude, axis)[2] * thrustN;
      pushN += upN > 0 ? upN : 0;
      areaM2 += Math.PI * radiusM ** 2;
    }
  }
  const { windMS, velocityMS } = air;
  return washOf({
    at: [north, east],
    heightM: -down - groundM(north, east),
    pushN,
    areaM2,
    pastMS: [windMS[0] - velocityMS[0], windMS[1] - velocityMS[1]],
  });
}

export class Plants {
  readonly group = new Group();
  readonly #ground: Ground;
  readonly #flow: FlowNodes;
  readonly #grass: Grass | undefined;
  #wind: Wind = STILL_AIR;

  constructor(ground: Ground, color: Color, quality: GrassQuality | undefined) {
    this.#ground = ground;
    this.#flow = new FlowNodes(ground.photos);
    if (quality !== undefined) {
      this.#grass = new Grass(ground, this.#flow, color, quality);
      this.group.add(this.#grass.mesh);
    }
  }

  /** Has `wind` blow from now on. */
  set wind(wind: Wind) {
    this.#wind = wind;
  }

  /** Moves everything as the air at `pose` does, with the rotors of an aircraft of `shape`. */
  move(shape: AirframeShape, pose: Pose): void {
    const { timeS, air, position } = pose;
    const at: MapVector = [position[0], position[1]];
    const wash = washUnder(shape, pose, this.#ground.land.heightM);
    this.#flow.show(flowOf(this.#wind, { timeS, at, crossedM: air.crossedM }, wash));
  }

  /** Gets ready for a picture from `camera`. */
  look(camera: PerspectiveCamera): void {
    this.#grass?.look(camera);
  }
}
