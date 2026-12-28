/**
 * The overlays in the scene: arrows, names, symbols and trails on one vehicle (#41).
 *
 * Every number is the engine's own, from the row of the moment shown. This only turns body axes to
 * the screen's, and makes newtons, newton meters and meters a second into meters.
 */
import { Group, Quaternion, Vector3 } from 'three/webgpu';
import type { Color } from 'three/webgpu';

import { rotorsOf, spanM } from '../airframe/shape.ts';
import type { AirframeShape } from '../airframe/shape.ts';
import { toRenderAttitude, toRenderPosition } from '../frames.ts';
import type { NedVector } from '../frames.ts';
import type { Pose } from '../interpolate.ts';
import { LoadFigure } from '../loading/figure.ts';
import type { Loads, LoadingShape } from '../loading/loads.ts';
import { rotorNames } from '../plots/rotor-names.ts';
import type { History } from '../time/history.ts';
import { Arrows } from './arrows.ts';
import type { Arrow } from './arrows.ts';
import { columnsOf, vectorAt } from './columns.ts';
import type { Columns } from './columns.ts';
import { Marks, label, massSymbol, pressureSymbol } from './marks.ts';
import type { Mark } from './marks.ts';
import type { OverlayName } from './names.ts';
import type { Palette } from './palette.ts';
import { scalesOf } from './scales.ts';
import { surfaceLine } from './surface-line.ts';
import type { Scales } from './scales.ts';
import { Trail } from './trail.ts';

/** Over the vehicle's span: the world's axes stand out beyond the body's. */
const BODY_AXIS = 0.55;
const WORLD_AXIS = 0.75;
const SURFACE_LINE = 0.2;
const DASH = 0.15;
const CENTER: NedVector = [0, 0, 0];

/** What to draw. */
export interface Moment {
  readonly row: Float64Array;
  readonly pose: Pose;
  readonly history: History;
  /** What the rotors and the wing carry; undefined while the page has not asked or not heard. */
  readonly loads: Loads | undefined;
  readonly flightMs: number;
  /** The height of a point of the page, 1 m from the camera. */
  readonly perPixel: number;
}

/** One arrow, and where in a row it is. */
interface Drawn extends Pick<Arrow, 'color' | 'heads'> {
  readonly overlay: OverlayName;
  readonly mark: Mark;
  /** Where it starts, body axes. */
  readonly start: NedVector;
  readonly axes: 'body' | 'world';
  /** How much of its unit 1 m stands for. */
  readonly perMeter: number;
  readonly read: (row: Float64Array) => NedVector;
}

/** What the arrows of one vehicle are made from. */
interface Parts {
  readonly shape: AirframeShape;
  readonly columns: Columns;
  readonly palette: Palette;
}

/** The axes called `names`, of the length `lengthM`, one color each. */
function axisArrows(
  overlay: 'body' | 'world',
  names: readonly string[],
  colors: readonly Color[],
  lengthM: number,
): readonly Drawn[] {
  return colors.map((color, axis) => {
    const along = [0, 1, 2].map((other) => (other === axis ? lengthM : 0));
    const [x = 0, y = 0, z = 0] = along;
    return {
      overlay,
      mark: label(names[axis] ?? ''),
      color,
      heads: 1,
      start: CENTER,
      axes: overlay,
      perMeter: 1,
      read: (): NedVector => [x, y, z],
    };
  });
}

function rotorArrows({ shape, columns, palette }: Parts, scales: Scales): readonly Drawn[] {
  const rotors = [...rotorsOf(shape)].sort((one, other) => one.index - other.index);
  const names = rotorNames(rotors);
  return rotors.flatMap(({ hub }, index) => {
    const [color, places] = [palette.rotors[index], columns.rotors[index]];
    if (color === undefined || places === undefined) {
      return [];
    }
    return {
      overlay: 'thrust',
      mark: label(names[index] ?? ''),
      color,
      heads: 1,
      start: hub,
      axes: 'body',
      perMeter: scales.force,
      read: (row): NedVector => vectorAt(row, places),
    };
  });
}

function bodyArrows({ shape, columns, palette }: Parts, scales: Scales): readonly Drawn[] {
  const { force, drag, moment, velocity } = columns;
  const vector = (places: typeof force): Drawn['read'] => {
    return (row) => vectorAt(row, places);
  };
  const usual = { heads: 1, start: CENTER, axes: 'world' } as const;
  return [
    {
      ...usual,
      overlay: 'drag',
      mark: label('drag'),
      color: palette.force,
      start: shape.centerOfPressure ?? CENTER,
      axes: 'body',
      perMeter: scales.drag,
      read: vector(drag),
    },
    {
      ...usual,
      overlay: 'force',
      mark: label('force'),
      color: palette.force,
      perMeter: scales.force,
      read: vector(force),
    },
    {
      ...usual,
      overlay: 'moment',
      mark: label('moment'),
      color: palette.moment,
      heads: 2,
      axes: 'body',
      perMeter: scales.moment,
      read: vector(moment),
    },
    {
      ...usual,
      overlay: 'velocity',
      mark: label('velocity'),
      color: palette.velocity,
      perMeter: scales.velocity,
      read: vector(velocity),
    },
  ];
}

/** From each hinge back along its control surface, at the angle that the engine has it. */
function surfaceArrows({ shape, columns, palette }: Parts): readonly Drawn[] {
  return shape.surfaces.flatMap((surface) => {
    const [line, place] = [surfaceLine(shape, surface), columns.surfaces[surface.index]];
    if (line === undefined || place === undefined) {
      return [];
    }
    return {
      overlay: 'surfaces',
      mark: label(surface.name),
      color: palette.surface,
      heads: 1,
      start: line.start,
      axes: 'body',
      perMeter: 1 / (SURFACE_LINE * spanM(shape)),
      read: (row): NedVector => line.toward(row[place] ?? Number.NaN),
    };
  });
}

/** Every arrow of a vehicle, the axes first, so that the others lie over them. */
function arrowsOf(parts: Parts): readonly Drawn[] {
  const { shape, palette } = parts;
  const [span, scales] = [spanM(shape), scalesOf(shape)];
  const world = [palette.world, palette.world, palette.world];
  return [
    ...axisArrows('world', ['N', 'E', 'D'], world, WORLD_AXIS * span),
    ...axisArrows('body', ['x', 'y', 'z'], palette.axes, BODY_AXIS * span),
    ...rotorArrows(parts, scales),
    ...bodyArrows(parts, scales),
    ...surfaceArrows(parts),
  ];
}

/** A place on the vehicle, its symbol and its name. */
interface Center {
  readonly place: NedVector;
  readonly marks: readonly Mark[];
}

function centersOf({ centerOfPressure }: AirframeShape): readonly Center[] {
  const mass = { place: CENTER, marks: [massSymbol(), label('CG', 'left')] };
  return centerOfPressure === undefined
    ? [mass]
    : [mass, { place: centerOfPressure, marks: [pressureSymbol(), label('CP', 'right')] }];
}

/** What a flight's rows and loads look like. */
export interface Layout {
  readonly fields: readonly string[];
  /** The most rows there will be. */
  readonly slots: number;
  readonly loading: LoadingShape;
}

export class Figure {
  readonly group = new Group();
  readonly #spanM: number;
  readonly #columns: Columns;
  readonly #arrows: Arrows;
  readonly #marks: Marks;
  readonly #drawn: readonly Drawn[];
  readonly #centers: readonly Center[];
  readonly #flown: Trail;
  readonly #told: Trail;
  readonly #loads: LoadFigure;
  readonly #place = new Vector3();
  readonly #attitude = new Quaternion();

  /** For a vehicle of `shape`, whose flight is laid out as `layout`. */
  constructor(shape: AirframeShape, { fields, slots, loading }: Layout, palette: Palette) {
    this.#spanM = spanM(shape);
    this.#columns = columnsOf(fields, rotorsOf(shape).length);
    const parts: Parts = { shape, columns: this.#columns, palette };
    this.#drawn = arrowsOf(parts);
    this.#centers = centersOf(shape);
    this.#arrows = new Arrows(this.#drawn.length, palette.ink.paper);
    this.#marks = new Marks(this.#everyMark(), palette.ink);
    const line = { color: palette.trail, edge: palette.ink.paper };
    const { place, target } = this.#columns;
    this.#flown = new Trail(slots, place, { ...line, dashM: undefined });
    this.#told = new Trail(slots, target, { ...line, dashM: DASH * this.#spanM });
    const { exposure, force, ink } = palette;
    this.#loads = new LoadFigure(shape, loading, { exposure, force, edge: ink.paper });
    const lines = [this.#flown.group, this.#told.group, this.#loads.group];
    this.group.add(...lines, this.#arrows.group, this.#marks.mesh);
    this.group.visible = false;
  }

  /** Shows the overlays in `on` at one moment. */
  show(on: ReadonlySet<OverlayName>, moment: Moment): void {
    const { pose, row, history, loads, flightMs, perPixel } = moment;
    this.group.visible = on.size > 0;
    if (on.size === 0) {
      return;
    }
    this.#place.set(...toRenderPosition(pose.position));
    this.#attitude.set(...toRenderAttitude(pose.attitude));
    this.#loads.show(on, loads, { place: this.#place, attitude: this.#attitude });
    this.#marks.begin(perPixel);
    this.#showArrows(on, row);
    if (on.has('centers')) {
      this.#showCenters();
    }
    this.#marks.finish();
    const trails = on.has('trails');
    for (const trail of [this.#flown, this.#told]) {
      trail.group.visible = trails;
    }
    if (trails) {
      this.#flown.show(history, flightMs, pose.position);
      this.#told.show(history, flightMs, vectorAt(row, this.#columns.target));
    }
  }

  dispose(): void {
    this.group.removeFromParent();
    this.#flown.dispose();
    this.#told.dispose();
    this.#loads.dispose();
    this.#arrows.dispose();
    this.#marks.dispose();
  }

  #everyMark(): readonly Mark[] {
    return [...this.#drawn.map(({ mark }) => mark), ...this.#centers.flatMap(({ marks }) => marks)];
  }

  #showArrows(on: ReadonlySet<OverlayName>, row: Float64Array): void {
    this.#arrows.begin(this.#spanM);
    const shown = this.#drawn.filter(({ overlay }) => on.has(overlay));
    for (const { mark, start, axes, perMeter, read, color, heads } of shown) {
      const vector = new Vector3(...toRenderPosition(read(row))).divideScalar(perMeter);
      if (axes === 'body') {
        vector.applyQuaternion(this.#attitude);
      }
      const tip = this.#arrows.add({ from: this.#onVehicle(start), vector, color, heads });
      if (tip !== undefined) {
        this.#marks.add(mark, tip, vector);
      }
    }
    this.#arrows.finish();
  }

  #showCenters(): void {
    for (const { place, marks } of this.#centers) {
      for (const mark of marks) {
        this.#marks.add(mark, this.#onVehicle(place));
      }
    }
  }

  /** Where the point `place` of the vehicle, body axes, is on the screen's axes. */
  #onVehicle(place: NedVector): Vector3 {
    return new Vector3(...toRenderPosition(place)).applyQuaternion(this.#attitude).add(this.#place);
  }
}
