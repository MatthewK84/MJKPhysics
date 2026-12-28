/** The level of quality and the number of points that the page finds by itself (#71). */
import { addressWithQuality } from '../address.ts';
import type { Options } from '../options.ts';
import type { FlightScene } from '../scene.ts';
import type { Strip } from '../strip.ts';
import { below, forget, keepTier, ownStore } from './choice.ts';
import { Keeper } from './keeper.ts';
import { Pacer, screenPeriodMs } from './pacer.ts';
import type { Tier } from './tiers.ts';

/** Points across for each point of the page, at least. With fewer, thin parts of a vehicle break up. */
const LEAST_POINTS = 0.6;

/**
 * Offers the levels of quality. Some of a level can only be chosen as the graphics start, so another one opens the
 * page again.
 */
export function offerQuality(strip: Strip, asked: Tier | undefined, used: Tier): void {
  strip.offerQuality({ asked, used }, (chosen) => {
    // Whoever has the page choose again wants more than it chose the last time.
    forget(ownStore());
    location.assign(addressWithQuality(location.href, chosen));
  });
}

/** What keeps the pictures coming, unless every point has to be drawn. */
export function keeperOf(
  scene: FlightScene,
  { isWhole, size }: Options,
  repaints: readonly number[],
): Keeper | undefined {
  if (isWhole || size !== undefined) {
    return undefined;
  }
  const least = LEAST_POINTS / scene.fullRatio;
  return new Keeper(scene, new Pacer(screenPeriodMs(repaints), least));
}

/**
 * What to do when this computer can't draw level `used`: take the next lower one from now on, if the page may
 * choose, and at once if it is early enough that nobody misses the flight's beginning.
 */
export function lowering(asked: Tier | undefined, used: Tier): (isEarly: boolean) => void {
  const next = asked === undefined ? below(used) : undefined;
  return (isEarly) => {
    if (next !== undefined && keepTier(ownStore(), next, Date.now()) && isEarly) {
      location.reload();
    }
  };
}
