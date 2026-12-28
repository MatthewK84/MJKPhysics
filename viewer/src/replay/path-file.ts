/** A camera's path as a file (#70), to keep it and to film other flights with it. */
import { ANCHORS, NO_PATH, withKey } from './camera-path.ts';
import type { CameraPath, PathKey } from './camera-path.ts';

const FORMAT_VERSION = 1;
/** Lenses see less than half of everything. */
const WIDEST_DEG = 170;
/** A day. */
const LONGEST_S = 86_400;
/** More keys than a person sets by hand in a day. */
const MOST_KEYS = 1000;

function wrong(what: string): Error {
  return new Error(`This is not a camera path: ${what}.`);
}

export function pathText({ anchor, keys }: CameraPath): string {
  const written = keys.map(({ timeS, position, vehicle, attitude, fovDeg, bend }) => ({
    time_s: timeS,
    position_m: position,
    vehicle_m: vehicle,
    attitude,
    fov_deg: fovDeg,
    bend,
  }));
  return JSON.stringify({ format_version: FORMAT_VERSION, anchor, keys: written }, undefined, 1);
}

/** The `count` numbers of the list `value`, called `name` in errors. */
function numbers(value: unknown, count: number, name: string): readonly number[] {
  const list: readonly unknown[] = Array.isArray(value) ? value : [];
  const found = list.filter(
    (own): own is number => typeof own === 'number' && Number.isFinite(own),
  );
  if (found.length !== count || list.length !== count) {
    throw wrong(`${name} has to be ${String(count)} numbers`);
  }
  return found;
}

type Fields = Readonly<Record<string, unknown>>;

/** The object `value`, called `name` in errors. */
function fieldsOf(value: unknown, name: string): Fields {
  if (typeof value !== 'object' || value === null) {
    throw wrong(`${name} is no object`);
  }
  return value as Fields;
}

/** The number called `name`, which has to be from `least` to `most`. */
function between(fields: Fields, name: string, least: number, most: number): number {
  const [value = Number.NaN] = numbers([fields[name]], 1, name);
  if (!(value >= least && value <= most)) {
    throw wrong(`${name} has to be from ${String(least)} to ${String(most)}`);
  }
  return value;
}

function place(fields: Fields, name: string): PathKey['position'] {
  const [x = 0, y = 0, z = 0] = numbers(fields[name], 3, name);
  return [x, y, z];
}

function attitudeOf(fields: Fields): PathKey['attitude'] {
  const [x = 0, y = 0, z = 0, w = 0] = numbers(fields['attitude'], 4, 'attitude');
  if (Math.abs(Math.hypot(x, y, z, w) - 1) > 1e-3) {
    throw wrong('an attitude is no unit quaternion');
  }
  return [x, y, z, w];
}

function keyFrom(value: unknown): PathKey {
  const fields = fieldsOf(value, 'a key');
  return {
    timeS: between(fields, 'time_s', 0, LONGEST_S),
    position: place(fields, 'position_m'),
    vehicle: place(fields, 'vehicle_m'),
    attitude: attitudeOf(fields),
    fovDeg: between(fields, 'fov_deg', 1, WIDEST_DEG),
    bend: between(fields, 'bend', 0, 1),
  };
}

function parsed(text: string): Fields {
  try {
    return fieldsOf(JSON.parse(text), 'the file');
  } catch (error) {
    throw error instanceof SyntaxError ? wrong('it is not JSON') : error;
  }
}

/** Reads a path. Throws if it is none. */
export function readPath(text: string): CameraPath {
  const { format_version: version, anchor: named, keys } = parsed(text);
  const anchor = ANCHORS.find((name) => name === named);
  if (version !== FORMAT_VERSION) {
    throw wrong(`its format_version is not ${String(FORMAT_VERSION)}`);
  }
  if (anchor === undefined || !Array.isArray(keys) || keys.length > MOST_KEYS) {
    throw wrong('it has no anchor or keys, or too many');
  }
  const read = (keys as readonly unknown[]).map(keyFrom);
  return read.reduce(withKey, { ...NO_PATH, anchor });
}
