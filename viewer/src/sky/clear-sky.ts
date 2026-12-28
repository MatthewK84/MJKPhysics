/** The light of the sun and of a clear sky on the ground, worked out from what is in the air (#64). */
import { colorOf } from './color.ts';
import type { Rgb } from './color.ts';
import { Glow } from './glow.ts';
import { gathered, piecesOf, turnedOnce } from './ray.ts';
import { SunThroughAir, throughAir } from './sunlight.ts';
import { Table } from './table.ts';

/** Illuminance from the sun above the air, facing it, in kilolux. */
const SUN_KLX = 133.8;
/** The sun's color above the air, with luminance 1: that of a black body of 5772 K. */
const SUN_COLOR: Rgb = [1.108, 0.977, 0.911];
/**
 * What the camera shows as white, with luminance 1: daylight of 5500 K, as a camera set for daylight does.
 * All light here comes from the sun, so the balance is made there.
 */
const WHITE: Rgb = [1.104, 0.987, 0.823];
/** The light above the air as the camera counts it, in kilolux. */
export const TOP_KLX: Rgb = colorOf((channel) => (SUN_KLX * SUN_COLOR[channel]) / WHITE[channel]);
/** The eye's height above the ground, in kilometers. */
const EYE_KM = 0.002;
const PIECES = 24;
/** Directions in the table: around from the sun to the point opposite it, and up from the horizon. */
export const VIEWS = { around: 64, up: 48 } as const;
/** Directions over which the light on the ground is added up. */
const SUM = { heights: 24, ways: 24 } as const;
/** The lowest sun that lights the ground as a lamp, in degrees. */
const LOWEST_SUN_DEG = 1;

/** The air, which is the same for every sun. */
export class Air {
  readonly sun = new SunThroughAir();
  readonly glow = new Glow(this.sun);
}

/** Where a direction is in the table, from 0 to 1. Both have more places near the sun and the horizon. */
export function placeOf(aroundRad: number, upRad: number): readonly [across: number, down: number] {
  return [Math.sqrt(aroundRad / Math.PI), Math.sqrt(Math.max(0, upRad) / (Math.PI / 2))];
}

/** The sky's luminance in kcd/m² in a direction, given by its angle around from the sun and above level. */
function skyToward(air: Air, sunRad: number, aroundRad: number, upRad: number): Rgb {
  const [up, sunUp] = [Math.sin(upRad), Math.sin(sunRad)];
  const turn = up * sunUp + Math.cos(upRad) * Math.cos(sunRad) * Math.cos(aroundRad);
  const pieces = piecesOf({ heightKm: EYE_KM, up, sunUp, turn }, PIECES);
  const once = turnedOnce(air.sun, turn);
  const more = air.glow.source;
  return colorOf((channel) => {
    const { light } = gathered(
      pieces,
      channel,
      (piece) => once(piece, channel) + more(piece, channel),
    );
    return TOP_KLX[channel] * light;
  });
}

/** A clear sky with the sun at one height. */
export class ClearSky {
  /** What the sun casts on a surface facing it, in kilolux. */
  readonly sunKlx: Rgb;
  /** What the sky without the sun casts on level ground, in kilolux. */
  readonly skyKlx: Rgb;
  readonly #sunRad: number;
  readonly #views: Table;

  constructor(air: Air, sunDeg: number) {
    if (!(sunDeg >= LOWEST_SUN_DEG && sunDeg <= 90)) {
      throw new RangeError(
        `the sun must be ${String(LOWEST_SUN_DEG)} to 90 degrees high, not ${String(sunDeg)}`,
      );
    }
    this.#sunRad = (sunDeg * Math.PI) / 180;
    const through = throughAir(EYE_KM, Math.sin(this.#sunRad));
    this.sunKlx = colorOf((channel) => TOP_KLX[channel] * through[channel]);
    this.#views = new Table(VIEWS.around, VIEWS.up, (across, down) =>
      skyToward(air, this.#sunRad, across * across * Math.PI, (down * down * Math.PI) / 2),
    );
    this.skyKlx = this.#onLevelGround();
  }

  /** The sine of the sun's height. */
  get sunUp(): number {
    return Math.sin(this.#sunRad);
  }

  /** What the sun and the sky cast on level ground, in kilolux. */
  get groundKlx(): Rgb {
    return colorOf((channel) => this.sunKlx[channel] * this.sunUp + this.skyKlx[channel]);
  }

  /** Luminance in kcd/m² at an angle around from the sun and one above level, in radians. */
  toward(aroundRad: number, upRad: number): Rgb {
    const [across, down] = placeOf(aroundRad, upRad);
    return colorOf((channel) => this.#views.at(across, down, channel));
  }

  /** Luminance at places in the table, row by row from the horizon up, for a picture of it. */
  get rows(): readonly Rgb[] {
    const { around, up } = VIEWS;
    return Array.from({ length: around * up }, (_, place) => {
      const across = (place % around) / (around - 1);
      const down = Math.floor(place / around) / (up - 1);
      return colorOf((channel) => this.#views.at(across, down, channel));
    });
  }

  #onLevelGround(): Rgb {
    const { heights, ways } = SUM;
    const total: [number, number, number] = [0, 0, 0];
    for (let look = 0; look < heights * ways; look += 1) {
      // Steps equal in sine squared each cast an equal share.
      const up = Math.asin(Math.sqrt((Math.floor(look / ways) + 0.5) / heights));
      const color = this.toward((Math.PI * ((look % ways) + 0.5)) / ways, up);
      total[0] += color[0];
      total[1] += color[1];
      total[2] += color[2];
    }
    return colorOf((channel) => (Math.PI * total[channel]) / (heights * ways));
  }
}
