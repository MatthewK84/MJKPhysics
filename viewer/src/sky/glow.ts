/**
 * Light that air has turned more than once: Hillaire's section 5.5.2.
 *
 * After two turns it comes from nearly everywhere alike. So a place is as if in the middle of air that is
 * the same all around, and each further turn sends on the same share of the light before. The sum of all
 * turns is then that of a geometric series: Eq. (SKY-3).
 */
import { TOP_KM, scattered } from './air.ts';
import { colorOf } from './color.ts';
import type { Rgb } from './color.ts';
import { gathered, groundLight, piecesOf } from './ray.ts';
import type { Ray, Source } from './ray.ts';
import type { SunThroughAir } from './sunlight.ts';
import { Table } from './table.ts';

const SIZE = { suns: 24, heights: 12 } as const;
/** Directions looked in from each place: the heights, and the ways around on one side of the sun. */
const LOOKS = { heights: 8, ways: 4 } as const;
const PIECES = 16;
/** A little inside the air, where a ray has some of it to cross in every direction. */
const MARGIN_KM = 0.001;

function scatteredAll(...[{ density }, channel]: Parameters<Source>): number {
  const { air, haze } = scattered(density, channel);
  return air + haze;
}

/** Rays in directions spread evenly around a place. The other side of the sun has the same light. */
function looksFrom(heightKm: number, sunUp: number): readonly Ray[] {
  const { heights, ways } = LOOKS;
  return Array.from({ length: heights * ways }, (_, look) => {
    const up = 1 - (2 * (Math.floor(look / ways) + 0.5)) / heights;
    const way = (Math.PI * ((look % ways) + 0.5)) / ways;
    const level = Math.sqrt((1 - up * up) * (1 - sunUp * sunUp));
    return { heightKm, up, sunUp, turn: up * sunUp + level * Math.cos(way) };
  });
}

/** The light at a place that has been turned at least twice, from any one direction. */
function glowAt(heightKm: number, sunUp: number, sun: SunThroughAir): Rgb {
  const once: Source = (piece, channel) =>
    (scatteredAll(piece, channel) * sun.at(piece.heightKm, piece.sunUp, channel)) / (4 * Math.PI);
  const looks = looksFrom(heightKm, sunUp).map((ray) => ({
    pieces: piecesOf(ray, PIECES),
    ground: groundLight(ray, sun),
  }));
  return colorOf((channel) => {
    let [light, sentOn] = [0, 0];
    for (const { pieces, ground } of looks) {
      const seen = gathered(pieces, channel, once);
      light += (seen.light + seen.left * ground[channel]) / looks.length;
      sentOn += gathered(pieces, channel, scatteredAll).light / looks.length;
    }
    return light / (1 - sentOn);
  });
}

/** The same for every height and sun, looked up. */
export class Glow {
  readonly #table: Table;

  constructor(sun: SunThroughAir) {
    this.#table = new Table(SIZE.suns, SIZE.heights, (across, down) =>
      glowAt(MARGIN_KM + down * down * (TOP_KM - 2 * MARGIN_KM), 2 * across - 1, sun),
    );
  }

  /** The light that air at a piece of a ray sends to the eye after two or more turns. */
  get source(): Source {
    return (piece, channel) => {
      const down = Math.sqrt(piece.heightKm / TOP_KM);
      return scatteredAll(piece, channel) * this.#table.at((piece.sunUp + 1) / 2, down, channel);
    };
  }
}
