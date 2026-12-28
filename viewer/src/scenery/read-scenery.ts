/** Reads what is around a flight out of the engine's memory into plain objects a worker can send. */
import { oneOf, rows, vector } from '../airframe/read-drawing.ts';
import type { Wind } from '../plants/flow.ts';
import type { Landscape } from '../terrain/land.ts';
import type { Landscape as EngineLandscape, Scenery } from '../wasm/mjk_wasm.js';
import type { SceneryShape, Solid, SolidKind } from './shape.ts';

const KINDS: readonly SolidKind[] = ['building', 'pole', 'trunk', 'crown', 'net'];
/** A solid's center, size and attitude. */
const NUMBERS_OF_A_SOLID = 10;

function solid(kind: string, row: readonly number[]): Solid {
  const [w = Number.NaN, x = Number.NaN, y = Number.NaN, z = Number.NaN] = row.slice(6);
  return {
    kind: oneOf(KINDS, kind),
    center: vector(row.slice(0, 3)),
    size: vector(row.slice(3, 6)),
    attitude: [w, x, y, z],
  };
}

/** A gust's start, its velocity, its length, and whether it falls again. */
const NUMBERS_OF_A_GUST = 6;

function wind([north = 0, east = 0]: Float64Array, gusts: Float64Array): Wind {
  return {
    steadyMS: [north, east],
    gusts: rows(gusts, NUMBERS_OF_A_GUST).map(
      ([startS = 0, toNorth = 0, toEast = 0, , lengthM = 1, falls = 0]) => ({
        startS,
        peakMS: [toNorth, toEast],
        lengthM,
        falls: falls === 1,
      }),
    ),
  };
}

/** Reads `landscape` and frees its memory in the engine. */
export function readLandscape(landscape: EngineLandscape): Landscape {
  const { southwest, spacing: spacingM, points, heights } = landscape;
  landscape.free();
  const [north = 0, east = 0] = southwest;
  const [toNorth = 0, toEast = 0] = points;
  return {
    southwest: [north, east],
    spacingM,
    points: [toNorth, toEast],
    heightsM: Float32Array.from(heights),
  };
}

/** Reads `scenery` and frees its memory in the engine. */
export function readScenery(scenery: Scenery): SceneryShape {
  const { kinds, solids, load, rope: ropeM, battery, rise } = scenery;
  const { wind: steady, gusts } = scenery;
  const terrain = scenery.take_terrain();
  scenery.free();
  const numbers = rows(solids, NUMBERS_OF_A_SOLID);
  const [north = 0, east = 0] = rise;
  return {
    solids: kinds.map((kind, index) => solid(kind, numbers[index] ?? [])),
    ...(load === undefined ? {} : { load: vector(load) }),
    ...(ropeM === undefined ? {} : { ropeM }),
    ...(battery === undefined ? {} : { battery: vector(battery) }),
    rise: { north, east },
    ...(steady === undefined ? {} : { wind: wind(steady, gusts) }),
    ...(terrain === undefined ? {} : { terrain: readLandscape(terrain) }),
  };
}
