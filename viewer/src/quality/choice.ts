/**
 * The level of quality that the page chooses by itself (#71): the usual one, or a lower one if that was too much
 * for this computer the last time.
 */
import { TIERS, USUAL_TIER } from './tiers.ts';
import type { Tier } from './tiers.ts';

const KEY = 'mjk-quality';
/** After a week, the usual level gets another chance: perhaps something else kept the computer busy. */
const KEPT_MS = 7 * 24 * 3600 * 1000;

/** The part of a browser's storage that this needs. */
export type Store = Pick<Storage, 'getItem' | 'setItem' | 'removeItem'>;

const NOTHING: Store = {
  getItem: () => null,
  setItem: () => undefined,
  removeItem: () => undefined,
};

/** What this browser keeps for the page, or nothing if it is told to refuse that. */
export function ownStore(): Store {
  try {
    return localStorage;
  } catch {
    return NOTHING;
  }
}

/** The next level down, if there is one. */
export function below(tier: Tier): Tier | undefined {
  return TIERS[TIERS.indexOf(tier) - 1];
}

/** The level to draw with at `nowMs`. Browsers may refuse to keep things, and then it is the usual one. */
export function chosenTier(store: Store, nowMs: number): Tier {
  try {
    const [name, time] = (store.getItem(KEY) ?? '').split(' ');
    const age = nowMs - Number(time);
    const tier = TIERS.find((known) => known === name);
    return tier !== undefined && age >= 0 && age < KEPT_MS ? tier : USUAL_TIER;
  } catch {
    return USUAL_TIER;
  }
}

/** Has the page choose `tier` from now on. False if the browser doesn't keep it. */
export function keepTier(store: Store, tier: Tier, nowMs: number): boolean {
  try {
    store.setItem(KEY, `${tier} ${String(nowMs)}`);
    return chosenTier(store, nowMs) === tier;
  } catch {
    return false;
  }
}

/** Has the page begin again with the usual level. */
export function forget(store: Store): void {
  try {
    store.removeItem(KEY);
  } catch {
    // A browser that keeps nothing has nothing to forget.
  }
}
