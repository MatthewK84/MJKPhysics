/**
 * What is around a flight, as the engine gives it (`crates/mjk-sim/src/drawing/scene.rs`, #83).
 *
 * Lengths are in meters. Every size and place is that of a shape the vehicle can touch.
 */
import type { NedQuaternion, NedVector } from '../frames.ts';

/** What a solid is. A tree is a trunk and a crown. */
export type SolidKind = 'building' | 'pole' | 'trunk' | 'crown' | 'net';

/** A solid that stands still. */
export interface Solid {
  readonly kind: SolidKind;
  /** World axes. */
  readonly center: NedVector;
  /** From side to side, along its own axes. */
  readonly size: NedVector;
  readonly attitude: NedQuaternion;
}

export interface SceneryShape {
  readonly solids: readonly Solid[];
  /** The sides of the box on the rope; a load without them is a point. */
  readonly load?: NedVector;
  readonly ropeM?: number;
  /** The sides of the battery that can come off. */
  readonly battery?: NedVector;
  /** How much the ground rises for each meter. */
  readonly rise: Rise;
}

/** How much a slope through the start rises for each meter north, and for each meter east. */
export interface Rise {
  readonly north: number;
  readonly east: number;
}

/** The height of the ground at a place, in meters up. */
export function groundHeightM({ north, east }: Rise, [x, y]: NedVector): number {
  return north * x + east * y;
}
