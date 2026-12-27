/** How much sunlight gets through the air to a place in it. */
import { GROUND_KM, TOP_KM, densityAt, heightAfter, lost, toGround, toTop } from './air.ts';
import { colorOf } from './color.ts';
import type { Channel, Rgb } from './color.ts';
import { Table } from './table.ts';

const STEPS = 40;
const SIZE = { width: 128, height: 32 } as const;
/** From the ground to the top of the air along the horizon. */
const HORIZON_KM = Math.sqrt((GROUND_KM + TOP_KM) ** 2 - GROUND_KM ** 2);

/** The share of light left after crossing all air from `heightKm` in a direction of sine `up`: Eq. (SKY-1). */
export function throughAir(heightKm: number, up: number): Rgb {
  const wholeKm = toTop(heightKm, up);
  // Short steps come first, where most of the haze is.
  const steps = Array.from({ length: STEPS }, (_, step) => ({
    lengthKm: (wholeKm * (2 * step + 1)) / STEPS ** 2,
    density: densityAt(heightAfter(heightKm, up, wholeKm * ((step + 0.5) / STEPS) ** 2)),
  }));
  return colorOf((channel) =>
    Math.exp(-steps.reduce((sum, step) => sum + step.lengthKm * lost(step.density, channel), 0)),
  );
}

/** How far the horizon is from `heightKm`. */
function horizonFrom(heightKm: number): number {
  return Math.sqrt(Math.max(0, (GROUND_KM + heightKm) ** 2 - GROUND_KM ** 2));
}

/**
 * The same for every height and direction that doesn't end at the ground, looked up. The table has the most
 * places near the horizon, where the light changes the most (E. Bruneton's layout).
 */
export class SunThroughAir {
  readonly #table = new Table(SIZE.width, SIZE.height, (across, down) => {
    const horizonKm = down * HORIZON_KM;
    const heightKm = Math.sqrt(horizonKm ** 2 + GROUND_KM ** 2) - GROUND_KM;
    const nearest = TOP_KM - heightKm;
    const awayKm = nearest + across * (horizonKm + HORIZON_KM - nearest);
    const middle = GROUND_KM + heightKm;
    const up =
      awayKm === 0 ? 1 : (HORIZON_KM ** 2 - horizonKm ** 2 - awayKm ** 2) / (2 * middle * awayKm);
    return throughAir(heightKm, Math.min(Math.max(up, -1), 1));
  });

  /** The share of sunlight there with the sun at a sine of `up`; none if the Earth is in between. */
  at(heightKm: number, up: number, channel: Channel): number {
    if (toGround(heightKm, up) !== undefined) {
      return 0;
    }
    const horizonKm = horizonFrom(heightKm);
    const nearest = TOP_KM - heightKm;
    const across = (toTop(heightKm, up) - nearest) / (horizonKm + HORIZON_KM - nearest);
    return this.#table.at(across, horizonKm / HORIZON_KM, channel);
  }
}
