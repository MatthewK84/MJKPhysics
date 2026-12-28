/**
 * The engineering view: what each part of the rotors and the wing carries, and how the air goes past (#68).
 *
 * Every number is the engine's own, from the moment shown. Everything here is drawn in body axes, in a
 * group that goes with the aircraft, so it changes only when the engine has said something new.
 */
import { Group } from 'three/webgpu';
import type { Color, Quaternion, Vector3 } from 'three/webgpu';

import { rotorsOf, spanM } from '../airframe/shape.ts';
import type { AirframeShape } from '../airframe/shape.ts';
import type { NedVector } from '../frames.ts';
import type { OverlayName } from '../overlays/names.ts';
import { Disks } from './disks.ts';
import { drawFlow, mostPieces } from './flow.ts';
import { Lines } from './lines.ts';
import type { DiskLoads, Loads, LoadingShape } from './loads.ts';
import { Ramp } from './ramp.ts';
import { loadScalesOf } from './scales.ts';
import type { LoadScales } from './scales.ts';
import { drawLift, drawThreads } from './wing.ts';

/** The overlays that need more from the engine than a row has. */
export const LOAD_OVERLAYS: readonly OverlayName[] = ['disks', 'flow', 'lift', 'tufts'];

const FLOW_PX = 1.5;
const WING_PX = 2;
/** The threads on the wing, over its span. */
const THREAD = 0.08;

/** The colors in the scene. */
export interface LoadColors {
  readonly exposure: number;
  /** Lift is a force, and has the color of one. */
  readonly force: Color;
  readonly edge: Color;
}

export class LoadFigure {
  readonly group = new Group();
  readonly #loading: LoadingShape;
  readonly #scales: LoadScales;
  readonly #hubs: readonly { readonly hub: NedVector; readonly axis: NedVector }[];
  readonly #spanM: number;
  readonly #force: Color;
  readonly #ramps: { readonly load: Ramp; readonly angle: Ramp };
  readonly #disks: Disks;
  readonly #flow: Lines;
  readonly #lift: Lines;
  readonly #threads: Lines;
  /** What is drawn now. */
  #shown: Loads | undefined;
  #on = '';

  constructor(shape: AirframeShape, loading: LoadingShape, { exposure, force, edge }: LoadColors) {
    this.#loading = loading;
    this.#scales = loadScalesOf(shape);
    this.#hubs = [...rotorsOf(shape)].sort((one, other) => one.index - other.index);
    this.#spanM = spanM(shape);
    this.#force = force;
    this.#ramps = { load: Ramp.called('load', exposure), angle: Ramp.called('angle', exposure) };
    this.#disks = new Disks(
      loading,
      this.#hubs.map(({ hub }) => hub),
    );
    const pieces = this.#hubs.length * mostPieces(loading.sectors);
    this.#flow = new Lines(pieces, FLOW_PX, edge);
    this.#lift = new Lines(2 * loading.strips, WING_PX, edge);
    this.#threads = new Lines(loading.strips, WING_PX, edge);
    const parts = [this.#flow, this.#lift, this.#threads].map(({ group }) => group);
    this.group.add(this.#disks.group, ...parts);
    this.group.visible = false;
  }

  /** Shows the overlays in `on` of `loads` on the aircraft at `place`; nothing without loads. */
  show(
    on: ReadonlySet<OverlayName>,
    loads: Loads | undefined,
    pose: { readonly place: Vector3; readonly attitude: Quaternion },
  ): void {
    const names = LOAD_OVERLAYS.filter((name) => on.has(name));
    this.group.visible = names.length > 0 && loads !== undefined;
    if (loads === undefined || names.length === 0) {
      return;
    }
    this.group.position.copy(pose.place);
    this.group.quaternion.copy(pose.attitude);
    const wanted = names.join();
    if (loads === this.#shown && wanted === this.#on) {
      return;
    }
    this.#shown = loads;
    this.#on = wanted;
    this.#draw(on, loads);
  }

  dispose(): void {
    this.group.removeFromParent();
    this.#disks.dispose();
    for (const lines of [this.#flow, this.#lift, this.#threads]) {
      lines.dispose();
    }
  }

  #draw(on: ReadonlySet<OverlayName>, { rotors, wing }: Loads): void {
    const strips = wing?.strips ?? [];
    const { pressurePa, liftNM } = this.#scales;
    this.#disks.show(on.has('disks') ? rotors : [], this.#ramps.load, pressurePa);
    for (const lines of [this.#flow, this.#lift, this.#threads]) {
      lines.begin();
    }
    if (on.has('flow')) {
      this.#drawFlow(rotors);
    }
    if (on.has('lift')) {
      drawLift(this.#lift, strips, { perMeter: liftNM, color: this.#force });
    }
    if (on.has('tufts')) {
      const lengthM = THREAD * this.#spanM;
      drawThreads(this.#threads, strips, { lengthM, ramp: this.#ramps.angle });
    }
    for (const lines of [this.#flow, this.#lift, this.#threads]) {
      lines.finish();
    }
  }

  #drawFlow(rotors: readonly (DiskLoads | undefined)[]): void {
    const scale = { ramp: this.#ramps.load, speedMS: this.#scales.speedMS };
    const { sectors } = this.#loading;
    this.#hubs.forEach(({ hub, axis }, index) => {
      const disk = rotors[index];
      if (disk !== undefined) {
        drawFlow(this.#flow, disk, { hub, up: axis, sectors }, scale);
      }
    });
  }
}
