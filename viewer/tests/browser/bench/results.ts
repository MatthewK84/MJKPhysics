/** What the bench answers. */

/** The light on a level matte card, in kilolux. */
export interface CardLight {
  readonly skyKlx: number;
  readonly sunKlx: number;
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
