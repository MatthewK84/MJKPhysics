/** What grows around a flight, and the air that moves it (#63). */
import { Group } from 'three/webgpu';
import type { Color, PerspectiveCamera, WebGPURenderer } from 'three/webgpu';

import type { AirframeShape } from '../airframe/shape.ts';
import type { MapVector } from '../downwash/wash.ts';
import { washUnder } from '../downwash/under.ts';
import type { Ground } from '../ground/ground.ts';
import { patchReader } from '../ground/noise.ts';
import type { Pose } from '../interpolate.ts';
import type { Quality } from '../quality/tiers.ts';
import { FlowNodes } from './flow-nodes.ts';
import { STILL_AIR, flowOf } from './flow.ts';
import type { Wind } from './flow.ts';
import { Grass } from './grass.ts';
import type { PlantColors } from './foliage.ts';
import { Trees } from './trees.ts';

export class Plants {
  readonly group = new Group();
  readonly #ground: Ground;
  readonly #flow: FlowNodes;
  readonly #grass: Grass | undefined;
  readonly #trees: Trees | undefined;
  readonly #patchAt = patchReader();
  #wind: Wind = STILL_AIR;

  constructor(
    renderer: WebGPURenderer,
    ground: Ground,
    colors: PlantColors & { readonly grass: Color },
    { grass, trees }: Pick<Quality, 'grass' | 'trees'>,
  ) {
    this.#ground = ground;
    this.#flow = new FlowNodes(ground.photos);
    if (grass !== undefined) {
      this.#grass = new Grass(ground, this.#flow, colors.grass, grass);
      this.group.add(this.#grass.mesh);
    }
    if (trees !== undefined) {
      this.#trees = new Trees(renderer, this.#flow, colors, trees);
      this.group.add(this.#trees.group);
    }
  }

  /** Has `wind` blow from now on. */
  set wind(wind: Wind) {
    this.#wind = wind;
  }

  /** Has everything grow on the ground as it is now. */
  grow(): void {
    const { land, isPaved } = this.#ground;
    this.#trees?.growOn({ heightM: land.heightM, patchAt: this.#patchAt, isPaved });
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
    this.#trees?.look(camera);
  }
}
