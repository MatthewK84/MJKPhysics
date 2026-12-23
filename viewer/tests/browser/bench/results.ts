/** What the bench answers. */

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
