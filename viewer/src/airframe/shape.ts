/**
 * An airframe's shape, as the engine gives it (`crates/mjk-sim/src/drawing.rs`, #36).
 *
 * Lengths are in meters. Positions and directions are in body axes (forward, right, down), from
 * the center of mass.
 */
import type { NedVector } from '../frames.ts';

/** What the body and arms are made of. */
export type FrameMaterial =
  'carbon-fiber' | 'aluminum' | 'circuit-board' | 'foam' | 'plastic' | 'composite';

/** What the vehicle stands on: a foot under each motor, or two rails, each on a leg. */
export type LandingGearKind = 'feet' | 'skids';

/** Which way a rotor turns, seen from the side its thrust points to. */
export type Spin = 'cw' | 'ccw';

/** A box with its sides along the body axes. */
export interface Box {
  readonly center: NedVector;
  readonly size: NedVector;
}

export interface RotorShape {
  /** Its place in the airframe file, from 0, which is also its place in the state. */
  readonly index: number;
  /** Where its thrust acts. */
  readonly hub: NedVector;
  /** The direction of its thrust, of length 1. */
  readonly axis: NedVector;
  readonly spin: Spin;
}

export interface BladeStation {
  /** Radius over the tip radius. */
  readonly radiusRatio: number;
  /** Chord over the tip radius. */
  readonly chordRatio: number;
  /** The chord line's angle to the plane of rotation. */
  readonly twistRad: number;
}

/** A point of a blade's section, in chords: aft of the leading edge, and up. */
export type SectionPoint = readonly [aft: number, up: number];

/** A propeller, and the rotors that carry one. */
export interface PropellerShape {
  readonly radiusM: number;
  readonly blades: number;
  /** Root to tip. */
  readonly stations: readonly BladeStation[];
  /** From the trailing edge over the top to the leading edge and back. */
  readonly section: readonly SectionPoint[];
  readonly rotors: readonly RotorShape[];
}

/** A wing's section at one place. */
export interface WingSection {
  readonly leadingEdge: NedVector;
  /** From the leading edge to the trailing edge. */
  readonly aft: NedVector;
  /** As long as the chord, square to it, toward the upper surface. */
  readonly up: NedVector;
}

/** The part of a strip that turns. */
export interface FlapShape {
  /** The surface it belongs to, as `SurfaceShape.index`. */
  readonly surface: number;
  /** Where it begins, in chords from the leading edge. */
  readonly hinge: number;
}

/** A piece of a wing, straight between its inner and its outer section. */
export interface WingStrip {
  readonly ends: readonly [inner: WingSection, outer: WingSection];
  readonly flap?: FlapShape;
}

/** One half of a wing, or the whole of one that is not mirrored. */
export interface WingShape {
  /** From the trailing edge over the top to the leading edge and back. */
  readonly section: readonly SectionPoint[];
  /** Root to tip. */
  readonly strips: readonly WingStrip[];
}

/** A control surface's hinge. */
export interface SurfaceShape {
  /** Its place in the airframe file, from 0, which is also its place in the state. */
  readonly index: number;
  readonly name: string;
  /** A point on its hinge line. */
  readonly hinge: NedVector;
  /** The hinge line's direction, of length 1: a positive angle turns about it by the right hand. */
  readonly axis: NedVector;
  readonly minRad: number;
  readonly maxRad: number;
}

/** An elliptical cross-section of a fuselage, upright and across the forward axis. */
export interface CrossSection {
  readonly center: NedVector;
  readonly widthM: number;
  readonly heightM: number;
}

export interface LandingGear {
  readonly kind: LandingGearKind;
  /** From the underside of the body to the ground. */
  readonly heightM: number;
}

export interface AirframeShape {
  readonly frameMaterial: FrameMaterial;
  /** `#rrggbb`. */
  readonly color?: string;
  /** Of a vehicle without wings. */
  readonly body: Box;
  readonly armWidthM: number;
  readonly motorDiameterM: number;
  readonly motorHeightM: number;
  readonly battery?: Box;
  readonly landingGear?: LandingGear;
  /** The file name of a glTF model of everything that does not turn, to draw instead of the above. */
  readonly model?: string;
  /** The airframe's reference point, where a model's origin goes. */
  readonly reference: NedVector;
  /** For the scale of the forces drawn on it. */
  readonly massKg: number;
  /** Where the airframe's drag acts, if its file gives it any. */
  readonly centerOfPressure?: NedVector;
  readonly propellers: readonly PropellerShape[];
  /** Wings, tails and fins; empty for a vehicle that has none. */
  readonly wings: readonly WingShape[];
  /** In the airframe file's order. */
  readonly surfaces: readonly SurfaceShape[];
  /** Each one's cross-sections, nose to tail. */
  readonly fuselages: readonly (readonly CrossSection[])[];
}

/** Every rotor, propeller by propeller. */
export function rotorsOf(shape: AirframeShape): readonly RotorShape[] {
  return shape.propellers.flatMap(({ rotors }) => rotors);
}

/** Twice the distance from the center of mass to the farthest blade tip or leading edge. */
export function spanM(shape: AirframeShape): number {
  const blades = shape.propellers.flatMap(({ radiusM, rotors }) =>
    rotors.map(({ hub }) => Math.hypot(...hub) + radiusM),
  );
  const wings = shape.wings.flatMap(({ strips }) =>
    strips.flatMap(({ ends }) => ends.map(({ leadingEdge }) => Math.hypot(...leadingEdge))),
  );
  return 2 * Math.max(0, ...blades, ...wings);
}

/** True for a vehicle that flies on wings. */
export function hasWings({ wings }: AirframeShape): boolean {
  return wings.length > 0;
}
