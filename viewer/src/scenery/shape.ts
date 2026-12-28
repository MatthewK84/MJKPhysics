/**
 * What is around a flight, as the engine gives it (`crates/mjk-sim/src/drawing/scene.rs`, #83).
 *
 * Lengths are in meters. Every size and place is that of a shape the vehicle can touch.
 */
import type { NedQuaternion, NedVector } from '../frames.ts';
import type { Wind } from '../plants/flow.ts';
import type { Landscape, Rise } from '../terrain/land.ts';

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
  /** The wind, if there is any. */
  readonly wind?: Wind;
  /** The ground, if it is uneven. */
  readonly terrain?: Landscape;
}
