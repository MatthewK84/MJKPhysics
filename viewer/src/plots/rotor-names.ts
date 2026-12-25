/** Short names for a vehicle's rotors, by where they are. */
import type { RotorShape } from '../airframe/shape.ts';

/** The place of a rotor: FR is front right, RL is rear left. */
function placeOf({ hub: [forward, right] }: RotorShape): string {
  return `${forward > 0 ? 'F' : 'R'}${right > 0 ? 'R' : 'L'}`;
}

/**
 * Each rotor's name, in the order of the state. One alone is the motor, and rotors that share a place are
 * numbered from 1.
 */
export function rotorNames(rotors: readonly RotorShape[]): readonly string[] {
  if (rotors.length === 1) {
    return ['motor'];
  }
  const places = [...rotors].sort((one, other) => one.index - other.index).map(placeOf);
  return new Set(places).size === places.length
    ? places
    : places.map((_, index) => String(index + 1));
}
