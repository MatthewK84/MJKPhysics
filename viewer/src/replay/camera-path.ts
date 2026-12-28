/**
 * A camera's path through a flight (#70): views at moments of the flight's time, and a smooth way from each to
 * the next.
 *
 * It is a function of the flight's time and nothing else, so a flight filmed twice is the same film.
 */
import { Quaternion, Vector3 } from 'three/webgpu';

import { lookingAt } from '../cameras/view.ts';
import type { Subject, View } from '../cameras/view.ts';

/** What the path is fixed to. */
export const ANCHORS = ['ground', 'vehicle'] as const;
export type Anchor = (typeof ANCHORS)[number];

type Three = readonly [x: number, y: number, z: number];
type Four = readonly [x: number, y: number, z: number, w: number];

/** One view, on the screen's axes: east, up and south. */
export interface PathKey {
  readonly timeS: number;
  readonly position: Three;
  /** Where the vehicle was then. */
  readonly vehicle: Three;
  /** The camera's attitude, scalar last. */
  readonly attitude: Four;
  readonly fovDeg: number;
  readonly bend: number;
}

export interface CameraPath {
  readonly anchor: Anchor;
  /** In the order of their times, no two at the same. */
  readonly keys: readonly PathKey[];
}

export const NO_PATH: CameraPath = { anchor: 'ground', keys: [] };

/** Keys closer than this are one: the new one takes the other's place. */
const APART_S = 0.05;

/** The view `view` of `subject` at `timeS`, as a key. */
export function keyOf(timeS: number, view: View, subject: Subject): PathKey {
  const { position: at, attitude: turned, fovDeg, bend } = view;
  const { x, y, z } = subject.place;
  return {
    timeS,
    position: [at.x, at.y, at.z],
    vehicle: [x, y, z],
    attitude: [turned.x, turned.y, turned.z, turned.w],
    fovDeg,
    bend,
  };
}

/** `path` with `key` in its place. */
export function withKey({ anchor, keys }: CameraPath, key: PathKey): CameraPath {
  const others = keys.filter(({ timeS }) => Math.abs(timeS - key.timeS) >= APART_S);
  return { anchor, keys: [...others, key].sort((a, b) => a.timeS - b.timeS) };
}

/** `path` without its key at `timeS`. */
export function withoutKey({ anchor, keys }: CameraPath, timeS: number): CameraPath {
  return { anchor, keys: keys.filter((key) => key.timeS !== timeS) };
}

/**
 * What goes smoothly from key to key: the camera's place, how it is turned away from the line to the vehicle,
 * and its lens. So a vehicle that is in the middle of the picture at two keys is there between them too.
 */
function numbersOf(
  { position, vehicle, attitude, fovDeg, bend }: PathKey,
  anchor: Anchor,
): number[] {
  const [place, target] = [new Vector3(...position), new Vector3(...vehicle)];
  const aside = lookingAt(place, target)
    .invert()
    .multiply(new Quaternion(...attitude));
  const from = anchor === 'vehicle' ? place.sub(target) : place;
  return [...from.toArray(), ...aside.toArray(), fovDeg, bend];
}

/** Each turn or its opposite, which is the same turn, whichever is nearer to the one before. */
function aligned(rows: readonly (readonly number[])[]): readonly (readonly number[])[] {
  const done: (readonly number[])[] = [];
  for (const row of rows) {
    const before = done.at(-1) ?? row;
    const alike = [3, 4, 5, 6].reduce((sum, at) => sum + (row[at] ?? 0) * (before[at] ?? 0), 0);
    done.push(alike < 0 ? row.map((own, at) => (at >= 3 && at <= 6 ? -own : own)) : row);
  }
  return done;
}

/** A path's numbers, ready to be read at any time. */
interface Track {
  readonly times: readonly number[];
  readonly rows: readonly (readonly number[])[];
}

/** The rate of number `at` at key `index`: the mean of the slopes beside it, and none at the ends. */
function rateAt({ times, rows }: Track, index: number, at: number): number {
  const slope = (from: number): number => {
    const [a = 0, b = 0] = [rows[from]?.[at], rows[from + 1]?.[at]];
    return (b - a) / ((times[from + 1] ?? 1) - (times[from] ?? 0));
  };
  if (index === 0 || index === times.length - 1) {
    return 0;
  }
  const [before, after] = [
    (times[index] ?? 0) - (times[index - 1] ?? 0),
    (times[index + 1] ?? 0) - (times[index] ?? 0),
  ];
  // The parabola through three keys has this slope at the middle one.
  return (slope(index - 1) * after + slope(index) * before) / (before + after);
}

/** The numbers at `timeS`: cubic from key to key, with the same speed on both sides of each, Eq. (FILM-1). */
function readAt(track: Track, timeS: number): readonly number[] {
  const { times, rows } = track;
  const next = times.findIndex((time) => time > timeS);
  const [first, last] = [rows[0] ?? [], rows.at(-1) ?? []];
  if (next <= 0) {
    return next === 0 ? first : last;
  }
  const [startS = 0, endS = 1] = [times[next - 1], times[next]];
  const span = endS - startS;
  const u = (timeS - startS) / span;
  // Hermite's four cubics.
  const [h00, h10] = [(1 + 2 * u) * (1 - u) ** 2, u * (1 - u) ** 2];
  const [h01, h11] = [u * u * (3 - 2 * u), u * u * (u - 1)];
  return first.map((_, at) => {
    const [a = 0, b = 0] = [rows[next - 1]?.[at], rows[next]?.[at]];
    const [ra, rb] = [rateAt(track, next - 1, at), rateAt(track, next, at)];
    return h00 * a + h10 * span * ra + h01 * b + h11 * span * rb;
  });
}

/** Reads the view of `subject` from `path` at its time; none from an empty path. */
export function viewsOf({ anchor, keys }: CameraPath): (subject: Subject) => View | undefined {
  const track: Track = {
    times: keys.map(({ timeS }) => timeS),
    rows: aligned(keys.map((key) => numbersOf(key, anchor))),
  };
  return ({ place, timeS }) => {
    const [x, y, z, ax, ay, az, aw, fovDeg, bend] = readAt(track, timeS);
    if (x === undefined || y === undefined || z === undefined) {
      return undefined;
    }
    const position = new Vector3(x, y, z);
    if (anchor === 'vehicle') {
      position.add(place);
    }
    const aside = new Quaternion(ax, ay, az, aw).normalize();
    const attitude = lookingAt(position, place).multiply(aside);
    return { position, attitude, fovDeg: fovDeg ?? 45, bend: bend ?? 0 };
  };
}
