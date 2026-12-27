/**
 * Colors in the scene that come out of the camera as they are in tokens.css (#41).
 *
 * The scene is lit by the sun, and the camera turns its light into a picture with AgX tone mapping.
 * An arrow is no part of that scene, but goes through the same camera and lens. So it is given the
 * light that the camera turns into its color: `film.ts` and AgX backward. The numbers are those of three.js's
 * `agxToneMapping`.
 */
import { Color, Matrix3, Vector3 } from 'three/webgpu';

import { undeveloped } from '../picture/film.ts';

/** Column by column. */
const TO_REC2020 = [0.6274, 0.0691, 0.0164, 0.3293, 0.9195, 0.088, 0.0433, 0.0113, 0.8956];
const FROM_REC2020 = [1.6605, -0.1246, -0.0182, -0.5876, 1.1329, -0.1006, -0.0728, -0.0083, 1.1187];
const INSET = [
  0.856627153315983, 0.137318972929847, 0.11189821299995, 0.0951212405381588, 0.761241990602591,
  0.0767994186031903, 0.0482516061458583, 0.101439036467562, 0.811302368396859,
];
const OUTSET = [
  1.1271005818144368, -0.1413297634984383, -0.14132976349843826, -0.11060664309660323,
  1.157823702216272, -0.11060664309660294, -0.016493938717834573, -0.016493938717834257,
  1.2519364065950405,
];
const DARKEST_EV = -12.47393;
const BRIGHTEST_EV = 4.026069;
/** Halvings that find a number between 0 and 1 to a millionth. */
const HALVINGS = 20;

/** AgX's contrast curve, which rises from 0 to 1. */
export function contrast(x: number): number {
  const x2 = x * x;
  const x4 = x2 * x2;
  const high = 15.5 * x4 * x2 - 40.14 * x4 * x + 31.96 * x4;
  return high - 6.868 * x2 * x + 0.4298 * x2 + 0.1191 * x - 0.00232;
}

/** Where the contrast curve reaches `y`, or the nearer end of it. */
function beforeContrast(y: number): number {
  let [low, high] = [0, 1];
  for (let halving = 0; halving < HALVINGS; halving += 1) {
    const middle = (low + high) / 2;
    if (contrast(middle) < y) {
      low = middle;
    } else {
      high = middle;
    }
  }
  return (low + high) / 2;
}

function undo(columns: readonly number[], vector: Vector3): Vector3 {
  return vector.applyMatrix3(new Matrix3().fromArray([...columns]).invert());
}

function each(vector: Vector3, change: (part: number) => number): Vector3 {
  return vector.set(change(vector.x), change(vector.y), change(vector.z));
}

/** The light in the scene that a camera with this `exposure` shows as `color`. */
export function lightShownAs(color: Color, exposure: number): Color {
  const { r, g, b } = undeveloped(color);
  const light = undo(FROM_REC2020, new Vector3(r, g, b));
  each(light, (part) => Math.max(part, 0) ** (1 / 2.2));
  each(undo(OUTSET, light), beforeContrast);
  each(light, (part) => 2 ** (part * (BRIGHTEST_EV - DARKEST_EV) + DARKEST_EV));
  undo(TO_REC2020, undo(INSET, light)).divideScalar(exposure);
  return new Color().setRGB(light.x, light.y, light.z);
}
