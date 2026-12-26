/** Reads an airframe's shape out of the engine's memory into plain objects a worker can send. */
import type { NedVector } from '../frames.ts';
import type {
  AirframeDrawing,
  FuselageDrawing,
  PropellerDrawing,
  RotorDrawing,
  StripDrawing,
  SurfaceDrawing,
  WingDrawing,
} from '../wasm/mjk_wasm.js';
import type {
  AirframeShape,
  BladeStation,
  Box,
  CrossSection,
  FrameMaterial,
  LandingGear,
  LandingGearKind,
  PropellerShape,
  RotorShape,
  SectionPoint,
  Spin,
  SurfaceShape,
  WingSection,
  WingShape,
  WingStrip,
} from './shape.ts';

const MATERIALS: readonly FrameMaterial[] = [
  'carbon-fiber',
  'aluminum',
  'circuit-board',
  'foam',
  'plastic',
  'composite',
];
const GEARS: readonly LandingGearKind[] = ['feet', 'skids'];
const SPINS: readonly Spin[] = ['cw', 'ccw'];

/** The one of `names` that `text` is. Fails if this page is older or newer than the engine. */
export function oneOf<Name extends string>(names: readonly Name[], text: string): Name {
  const found = names.find((name) => name === text);
  if (found === undefined) {
    throw new RangeError(`"${text}" is not one of ${names.join(', ')}`);
  }
  return found;
}

/** `numbers` in rows of `width`. */
export function rows(numbers: Float64Array, width: number): readonly (readonly number[])[] {
  return Array.from({ length: numbers.length / width }, (_, row) =>
    Array.from(numbers.subarray(row * width, (row + 1) * width)),
  );
}

export function vector([
  x = Number.NaN,
  y = Number.NaN,
  z = Number.NaN,
]: Iterable<number>): NedVector {
  return [x, y, z];
}

function box(numbers: Float64Array): Box {
  return { center: vector(numbers.subarray(0, 3)), size: vector(numbers.subarray(3, 6)) };
}

/** Reads `drawing` and frees its memory in the engine. */
function readRotor(drawing: RotorDrawing): RotorShape {
  const { index, hub, axis, spin } = drawing;
  drawing.free();
  return { index, hub: vector(hub), axis: vector(axis), spin: oneOf(SPINS, spin) };
}

function station(row: readonly number[]): BladeStation {
  const [radiusRatio, chordRatio, twistRad] = vector(row);
  return { radiusRatio, chordRatio, twistRad };
}

function point([aft = Number.NaN, up = Number.NaN]: readonly number[]): SectionPoint {
  return [aft, up];
}

/** Reads `drawing` and frees its memory in the engine. */
function readPropeller(drawing: PropellerDrawing): PropellerShape {
  const { radius: radiusM, blades, stations, section, rotors } = drawing;
  drawing.free();
  return {
    radiusM,
    blades,
    stations: rows(stations, 3).map(station),
    section: rows(section, 2).map(point),
    rotors: rotors.map(readRotor),
  };
}

function wingSection(numbers: Float64Array): WingSection {
  return {
    leadingEdge: vector(numbers.subarray(0, 3)),
    aft: vector(numbers.subarray(3, 6)),
    up: vector(numbers.subarray(6, 9)),
  };
}

/** Reads `drawing` and frees its memory in the engine. */
function readStrip(drawing: StripDrawing): WingStrip {
  const { ends, surface, hinge } = drawing;
  drawing.free();
  return {
    ends: [wingSection(ends.subarray(0, 9)), wingSection(ends.subarray(9, 18))],
    ...(surface === undefined || hinge === undefined ? {} : { flap: { surface, hinge } }),
  };
}

/** Reads `drawing` and frees its memory in the engine. */
function readWing(drawing: WingDrawing): WingShape {
  const { section, strips } = drawing;
  drawing.free();
  return { section: rows(section, 2).map(point), strips: strips.map(readStrip) };
}

/** Reads `drawing` and frees its memory in the engine. */
function readSurface(drawing: SurfaceDrawing): SurfaceShape {
  const { index, name, hinge, axis, limits } = drawing;
  drawing.free();
  const [minRad = Number.NaN, maxRad = Number.NaN] = limits;
  return { index, name, hinge: vector(hinge), axis: vector(axis), minRad, maxRad };
}

/** Reads `drawing` and frees its memory in the engine. */
function readFuselage(drawing: FuselageDrawing): readonly CrossSection[] {
  const { sections } = drawing;
  drawing.free();
  return rows(sections, 5).map((row) => {
    const [, , , widthM = Number.NaN, heightM = Number.NaN] = row;
    return { center: vector(row), widthM, heightM };
  });
}

function readGear({
  landing_gear: kind,
  landing_gear_height: heightM,
}: AirframeDrawing): LandingGear | undefined {
  return kind === undefined || heightM === undefined
    ? undefined
    : { kind: oneOf(GEARS, kind), heightM };
}

/** Reads `drawing` and frees its memory in the engine. */
export function readDrawing(drawing: AirframeDrawing): AirframeShape {
  const { color, battery, model, center_of_pressure: pressure } = drawing;
  const landingGear = readGear(drawing);
  const shape: AirframeShape = {
    frameMaterial: oneOf(MATERIALS, drawing.frame_material),
    ...(color === undefined ? {} : { color }),
    body: box(drawing.body),
    armWidthM: drawing.arm_width,
    motorDiameterM: drawing.motor_diameter,
    motorHeightM: drawing.motor_height,
    ...(battery === undefined ? {} : { battery: box(battery) }),
    ...(landingGear === undefined ? {} : { landingGear }),
    ...(model === undefined ? {} : { model }),
    reference: vector(drawing.reference),
    massKg: drawing.mass,
    ...(pressure === undefined ? {} : { centerOfPressure: vector(pressure) }),
    propellers: drawing.propellers.map(readPropeller),
    wings: drawing.wings.map(readWing),
    surfaces: drawing.surfaces.map(readSurface),
    fuselages: drawing.fuselages.map(readFuselage),
  };
  drawing.free();
  return shape;
}
