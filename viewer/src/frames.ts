/**
 * From the engine's axes to the screen's: the only module that swaps axes (#34).
 *
 * The engine works in north-east-down world axes and forward-right-down body axes, with
 * scalar-first quaternions. three.js works in axes that point east, up and south, and stores a
 * quaternion's scalar last. The same rotation takes world axes and body axes to the screen's
 * (docs/src/conventions.md, section 2.4), so shapes given in body axes also go through
 * `toRenderPosition`.
 */

/** North, east and down (or forward, right and down), in meters. */
export type NedVector = readonly [x: number, y: number, z: number];

/** Attitude from body to world, scalar first. */
export type NedQuaternion = readonly [w: number, x: number, y: number, z: number];

/** East, up and south, in meters: the order three.js takes. */
export type RenderVector = readonly [x: number, y: number, z: number];

/** An attitude on the screen, scalar last: the order three.js takes. */
export type RenderQuaternion = readonly [x: number, y: number, z: number, w: number];

/**
 * From a glTF model's axes to the screen's. A model's front is toward +Z and its top toward +Y, so
 * its right is toward -X (glTF 2.0, section 3.4): half a turn about the vertical.
 */
export const MODEL_ATTITUDE: RenderQuaternion = [0, 1, 0, 0];

/** Zero without a sign: `-0` prints and compares differently from `0`. */
function negated(value: number): number {
  return value === 0 ? 0 : -value;
}

/** A position on the screen (CONV-4). */
export function toRenderPosition([north, east, down]: NedVector): RenderVector {
  return [east, negated(down), negated(north)];
}

/** An attitude on the screen (CONV-5). */
export function toRenderAttitude([w, x, y, z]: NedQuaternion): RenderQuaternion {
  return [y, negated(z), negated(x), w];
}
