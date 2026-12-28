/**
 * Noise that is spread evenly over each small part of the picture: J. Jimenez's ("Next Generation
 * Post Processing in Call of Duty," SIGGRAPH 2014 course).
 */
import type { Node } from 'three/webgpu';
import { fract, vec2 } from 'three/tsl';

/** A number from 0 to 1 for the point `place` of the picture. */
export function evenNoise(place: Node<'vec2'>): Node<'float'> {
  return fract(fract(place.dot(vec2(0.06711056, 0.00583715))).mul(52.9829189));
}
