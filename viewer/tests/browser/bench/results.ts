/** What the bench answers. */
import type { PropellerShape } from '../../../src/airframe/shape.ts';

/** The light on a level matte card, in kilolux. */
export interface CardLight {
  readonly skyKlx: number;
  readonly sunKlx: number;
}

/** The draw calls an airframe adds to a picture. */
export interface AirframeCalls {
  readonly scenario: string;
  /** Without shadows. */
  readonly calls: number;
  /** With them: each shadow map in use draws the vehicle again. */
  readonly withShadows: number;
}

/** What the viewer says to a model it does not draw; empty if it draws it. */
export interface Refusal {
  readonly refused: string;
}

/** A propeller's opacity at a point of a picture taken along its axis. */
export interface BlurPoint {
  readonly atM: number;
  /** From the picture's right, in the direction the rotor turns. */
  readonly angleRad: number;
  /** The point's row, from 0 at the top of the picture to 1 at the bottom. */
  readonly row: number;
  readonly opacity: number;
}

/** A propeller in one picture. */
export interface BlurView {
  readonly spin: 'cw' | 'ccw';
  readonly turnedRad: number;
  readonly sweepRad: number;
  /** How far the rotor turns while the picture is read. */
  readonly readoutRad: number;
  readonly points: readonly BlurPoint[];
}

export interface BlurViews {
  readonly propeller: PropellerShape;
  readonly views: readonly BlurView[];
}

/** How the picture of a propeller changes as its speed rises a little at a time. */
export interface BlurSteps {
  readonly propeller: PropellerShape;
  readonly steps: readonly {
    readonly sweepRad: number;
    /** The most that the opacity of a point changed since the step before. */
    readonly most: number;
    /** The mean opacity of the picture. */
    readonly mean: number;
  }[];
}

/** The vehicle's shadow in one picture. */
export interface ShadowView {
  /** The points of the picture inside it. */
  readonly points: number;
  /** The brightness of its darkest point, as a share of the brightness without it. */
  readonly darkest: number;
  /** Its middle, in meters from the start. */
  readonly north: number;
  readonly east: number;
  /** Its width along east, in meters. */
  readonly widthM: number;
}
