/**
 * Where the rotors and the main wing carry their thrust and lift at one moment (#68), read from the row
 * of numbers that the engine writes (`crates/mjk-sim/src/loading.rs`).
 */

/** How many of each there are in a row. */
export interface LoadingShape {
  readonly rotors: number;
  /** The rings of a rotor's disk, from the hub to the tips. */
  readonly rings: number;
  /** The sectors of each ring, from the trailing side to the advancing side and on around. */
  readonly sectors: number;
  /** The strips of the wing, from the left tip to the right. */
  readonly strips: number;
}

/** A direction or a place in body axes: forward, right and down, m. */
export type BodyVector = readonly [number, number, number];

/** One rotor's disk. */
export interface DiskLoads {
  /** Where the blades begin and end, m from the hub. */
  readonly rootM: number;
  readonly tipM: number;
  /** The way the air goes over the disk, where the sectors begin. */
  readonly trailing: BodyVector;
  /** The side a quarter turn on, where the blades advance. */
  readonly advancing: BodyVector;
  /** The hub's speed through the air along the rotor's thrust, positive in climb, and across it, m/s. */
  readonly axialMS: number;
  readonly edgewiseMS: number;
  /** Thrust over area, Pa: ring by ring, and sector by sector in each. */
  readonly pressurePa: Float64Array;
  /** How fast the rotor pushes the air down through it, m/s, in the same order. */
  readonly inducedMS: Float64Array;
}

/** One strip of the wing. */
export interface StripLoads {
  /** A quarter of the chord behind the leading edge, from the center of mass. */
  readonly place: BodyVector;
  /** Lift over span, N/m. */
  readonly liftNM: number;
  /** The angle of attack there, rad. */
  readonly alphaRad: number;
}

/** The wing. */
export interface WingLoads {
  /** How wide each strip is, m. */
  readonly widthM: number;
  readonly strips: readonly StripLoads[];
}

/** Everything at one moment. */
export interface Loads {
  /** Undefined for a rotor that the aircraft does not have. */
  readonly rotors: readonly (DiskLoads | undefined)[];
  /** Undefined without a wing. */
  readonly wing: WingLoads | undefined;
}

/** The numbers before a rotor's sectors: two radii, two directions and two speeds. */
const DISK_HEAD = 10;
/** The numbers of a strip. */
const STRIP_LENGTH = 5;

function rotorLength({ rings, sectors }: LoadingShape): number {
  return DISK_HEAD + 2 * rings * sectors;
}

/** How many numbers a row of `shape` has. */
export function loadingLength(shape: LoadingShape): number {
  return shape.rotors * rotorLength(shape) + 1 + shape.strips * STRIP_LENGTH;
}

/** The shape from the numbers that the engine gives. */
export function readShape(numbers: ArrayLike<number>): LoadingShape {
  const [rotors, rings, sectors, strips] = Array.from(numbers);
  if (
    rotors === undefined ||
    rings === undefined ||
    sectors === undefined ||
    strips === undefined
  ) {
    throw new RangeError('the engine does not say how its loading is laid out');
  }
  return { rotors, rings, sectors, strips };
}

function at(row: Float64Array, index: number): number {
  return row[index] ?? Number.NaN;
}

function vector(row: Float64Array, start: number): BodyVector {
  return [at(row, start), at(row, start + 1), at(row, start + 2)];
}

function disk(row: Float64Array, start: number, count: number): DiskLoads | undefined {
  if (Number.isNaN(at(row, start))) {
    return undefined;
  }
  const first = start + DISK_HEAD;
  return {
    rootM: at(row, start),
    tipM: at(row, start + 1),
    trailing: vector(row, start + 2),
    advancing: vector(row, start + 5),
    axialMS: at(row, start + 8),
    edgewiseMS: at(row, start + 9),
    pressurePa: row.slice(first, first + count),
    inducedMS: row.slice(first + count, first + 2 * count),
  };
}

function strip(row: Float64Array, start: number): StripLoads {
  return {
    place: vector(row, start),
    liftNM: at(row, start + 3),
    alphaRad: at(row, start + 4),
  };
}

/** What `row`, laid out as `shape`, says. It copies the numbers, so the engine may change the row. */
export function readLoads(row: Float64Array, shape: LoadingShape): Loads {
  const each = rotorLength(shape);
  const rotors = Array.from({ length: shape.rotors }, (_, index) =>
    disk(row, index * each, shape.rings * shape.sectors),
  );
  const start = shape.rotors * each;
  const widthM = at(row, start);
  if (Number.isNaN(widthM)) {
    return { rotors, wing: undefined };
  }
  const strips = Array.from({ length: shape.strips }, (_, index) =>
    strip(row, start + 1 + index * STRIP_LENGTH),
  );
  return { rotors, wing: { widthM, strips } };
}

/** The area of one sector of each ring, m². The rings are as wide as each other. */
export function sectorAreas(own: DiskLoads, { rings, sectors }: LoadingShape): readonly number[] {
  const width = (own.tipM - own.rootM) / rings;
  return Array.from({ length: rings }, (_, ring) => {
    const inner = own.rootM + ring * width;
    return (Math.PI * width * (2 * inner + width)) / sectors;
  });
}
