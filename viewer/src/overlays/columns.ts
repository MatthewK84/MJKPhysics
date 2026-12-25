/** Where the engine's rows have what the overlays draw. Nothing here works out a load (#41). */
import type { NedVector } from '../frames.ts';

/** The places of a vector's three numbers in a row. */
export type Triple = readonly [x: number, y: number, z: number];

export interface Columns {
  /** Each rotor's force, body axes. */
  readonly rotors: readonly Triple[];
  /** Each control surface's angle, and zeros for those the vehicle does not have. */
  readonly surfaces: readonly number[];
  /** Body axes. */
  readonly drag: Triple;
  /** The force of the air in all, world axes. */
  readonly force: Triple;
  /** Its moment, body axes. */
  readonly moment: Triple;
  /** World axes. */
  readonly velocity: Triple;
  readonly place: Triple;
  /** Where the controller is told to be. */
  readonly target: Triple;
}

/** Finds the numbers by the names of a row's `fields`, for a vehicle with `rotors` rotors. */
export function columnsOf(fields: readonly string[], rotors: number): Columns {
  const triple = (...names: readonly [string, string, string]): Triple => {
    const [x, y, z] = names.map((name) => fields.indexOf(name));
    if (x === undefined || y === undefined || z === undefined || Math.min(x, y, z) < 0) {
      throw new RangeError(`the engine has no fields called ${names.join(', ')}`);
    }
    return [x, y, z];
  };
  const body = (name: string, end = ''): Triple =>
    triple(`${name}_x${end}`, `${name}_y${end}`, `${name}_z${end}`);
  const world = (name: string): Triple => triple(`${name}_north`, `${name}_east`, `${name}_down`);
  return {
    rotors: Array.from({ length: rotors }, (_, index) => body('rotor_force', `_${String(index)}`)),
    surfaces: fields.flatMap((name, place) => (name.startsWith('surface_angle_') ? [place] : [])),
    drag: body('drag'),
    force: world('aero_force'),
    moment: body('aero_moment'),
    velocity: world('velocity'),
    place: triple('north', 'east', 'down'),
    target: world('position_setpoint'),
  };
}

/** The vector at `places` in `row`; NaN where the flight has none. */
export function vectorAt(row: Float64Array, [x, y, z]: Triple): NedVector {
  return [row[x] ?? Number.NaN, row[y] ?? Number.NaN, row[z] ?? Number.NaN];
}
