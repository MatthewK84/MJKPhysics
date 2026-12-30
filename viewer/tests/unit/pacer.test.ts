/** The number of points and the level of quality that the page finds by itself (#71). */
import assert from 'node:assert/strict';
import { test } from 'node:test';

import { below, chosenTier, forget, keepTier } from '../../src/quality/choice.ts';
import type { Store } from '../../src/quality/choice.ts';
import { Keeper } from '../../src/quality/keeper.ts';
import type { TooMuch } from '../../src/quality/keeper.ts';
import { Pacer, screenPeriodMs } from '../../src/quality/pacer.ts';

/** A graphics card: some of a picture's time goes with its points, and some does not. */
interface Card {
  readonly pointsMs: number;
  readonly restMs: number;
}

/** How long a picture is shown on a screen that repaints every `periodMs`. */
function shownMs({ pointsMs, restMs }: Card, share: number, periodMs: number): number {
  // Pictures wait in line for the screen, so on average they come as fast as the card makes them.
  return Math.max(restMs + pointsMs * share ** 2, periodMs);
}

/** Has `pacer` watch `card` for `lengthS`, and gives each share that it chose, in turn. */
function watched(pacer: Pacer, card: Card, lengthS: number, periodMs = 1000 / 60): number[] {
  const shares = [pacer.share];
  for (let timeMs = 0; timeMs < 1000 * lengthS;) {
    const tookMs = shownMs(card, pacer.share, periodMs);
    pacer.took(tookMs);
    timeMs += tookMs;
    if (shares.at(-1) !== pacer.share) {
      shares.push(pacer.share);
    }
  }
  return shares;
}

void test('a card that keeps up draws every point', () => {
  const pacer = new Pacer(1000 / 60, 0.5);
  assert.deepEqual(watched(pacer, { pointsMs: 12, restMs: 2 }, 120), [1]);
  assert.equal(pacer.isHopeless, false);
});

void test('a slow card gets as few points as it needs at once, and keeps them', () => {
  const pacer = new Pacer(1000 / 60, 0.5);
  const card = { pointsMs: 26, restMs: 2 };
  assert.deepEqual(watched(pacer, card, 4), [1, 0.72]);
  assert.ok(shownMs(card, pacer.share, 0) < 1000 / 60);
});

void test('more points are tried less and less often if they were too much', () => {
  const pacer = new Pacer(1000 / 60, 0.5);
  const card = { pointsMs: 26, restMs: 2 };
  const tries = [60, 60, 60, 60].map((lengthS) => watched(pacer, card, lengthS).length - 1);
  assert.ok((tries[0] ?? 0) >= 4, String(tries));
  assert.ok((tries[3] ?? Infinity) <= 2, String(tries));
  assert.equal(pacer.isHopeless, false);
});

void test('points come back when the card has time again', () => {
  const pacer = new Pacer(1000 / 60, 0.5);
  watched(pacer, { pointsMs: 40, restMs: 2 }, 5);
  assert.ok(pacer.share < 0.7);
  watched(pacer, { pointsMs: 8, restMs: 2 }, 60);
  assert.equal(pacer.share, 1);
});

void test('a card that can not keep up with the fewest points is told of', () => {
  const pacer = new Pacer(1000 / 60, 0.5);
  watched(pacer, { pointsMs: 200, restMs: 5 }, 10);
  assert.equal(pacer.isHopeless, true);
  // It still draws few: they make it faster, if not fast.
  assert.equal(pacer.share, 0.52);
});

void test('if fewer points do not help, every one is drawn again', () => {
  const pacer = new Pacer(1000 / 60, 0.5);
  const shares = watched(pacer, { pointsMs: 2, restMs: 40 }, 30);
  assert.deepEqual(shares, [1, 0.61, 0.52, 1]);
  assert.equal(pacer.isHopeless, true);
});

void test('no fewer points are drawn than look right', () => {
  const pacer = new Pacer(1000 / 60, 0.6);
  watched(pacer, { pointsMs: 200, restMs: 5 }, 10);
  assert.equal(pacer.share, 0.61);
});

void test('a slow or a fast screen is not taken for a slow or a fast card', () => {
  const slow = new Pacer(1000 / 30, 0.5);
  assert.deepEqual(watched(slow, { pointsMs: 12, restMs: 2 }, 30, 1000 / 30), [1]);
  // 72 pictures a second are enough on a screen that could show 144.
  const fast = new Pacer(1000 / 144, 0.5);
  assert.deepEqual(watched(fast, { pointsMs: 12, restMs: 2 }, 30, 1000 / 144), [1]);
});

void test('one late picture says nothing', () => {
  const pacer = new Pacer(1000 / 60, 0.5);
  for (let picture = 0; picture < 600; picture += 1) {
    pacer.took(picture % 50 === 0 ? 180 : 1000 / 60);
  }
  assert.equal(pacer.share, 1);
});

void test("a screen's period is found among late pictures", () => {
  const intervals = [16.7, 210, 16.6, 33.4, 16.7, 16.7, 480, 16.8];
  assert.ok(Math.abs((screenPeriodMs(intervals) ?? 0) - 16.7) < 0.1);
  assert.equal(screenPeriodMs([]), undefined);
  // A computer that is busy all the while says nothing of its screen.
  assert.equal(screenPeriodMs(intervals.map((interval) => interval + 400)), undefined);
  assert.equal(screenPeriodMs(intervals.slice(1)), undefined);
});

/** When a flight on a slow card begins and has everything there, in pictures and in milliseconds. */
interface Start {
  readonly openMs?: number;
  readonly complete?: number;
}

/** The shares that a keeper chose for a flight on a slow card, and its calls for help. */
function kept(
  stands: (picture: number) => boolean,
  { openMs = 0, complete = 100 }: Start = {},
): readonly [readonly number[], readonly TooMuch[]] {
  const shares: number[] = [];
  const thin = (share: number): void => {
    shares.push(share);
  };
  const keeper = new Keeper({ thin }, new Pacer(1000 / 60, 0.5));
  const calls: TooMuch[] = [];
  let flightMs = 0;
  for (let picture = 0; picture < complete + 200; picture += 1) {
    if (picture === complete) {
      keeper.begin();
    }
    flightMs += stands(picture) ? 0 : 50;
    const call = keeper.frame(openMs + 50 * picture, flightMs);
    calls.push(...(call === undefined ? [] : [call]));
  }
  return [shares, calls];
}

void test('nothing is judged before everything is there, and help is called for once', () => {
  const [shares, calls] = kept(() => false);
  assert.ok(shares.slice(0, 100).every((share) => share === 1));
  assert.ok(shares.slice(100).some((share) => share < 1));
  assert.deepEqual(calls, ['early']);
});

void test('a flight that stands still is drawn with every point', () => {
  const [shares, calls] = kept((picture) => picture >= 135);
  assert.ok((shares[134] ?? 1) < 1);
  assert.ok(shares.slice(135).every((share) => share === 1));
  assert.deepEqual(calls, []);
});

void test('it is early while the flight is young, however long the page took to open', () => {
  assert.deepEqual(kept(() => false, { openMs: 100_000 })[1], ['early']);
  // A flight that waits at its first moment has not begun.
  assert.deepEqual(kept((picture) => picture < 700, { complete: 700 })[1], ['early']);
  assert.deepEqual(kept(() => false, { complete: 700 })[1], ['late']);
});

void test('it is early too if a very slow card showed only a few pictures', () => {
  const keeper = new Keeper({ thin: (): void => undefined }, new Pacer(undefined, 0.6));
  keeper.begin();
  const calls = Array.from({ length: 40 }, (_, picture) => keeper.frame(6000 * picture, picture));
  const said = calls.findIndex((call) => call !== undefined);
  assert.equal(calls[said], 'early');
  assert.ok(said * 6000 > 30_000, String(said));
});

/** A browser's storage. */
function store(): Store {
  const texts = new Map<string, string>();
  return {
    getItem: (key) => texts.get(key) ?? null,
    setItem: (key, text): void => {
      texts.set(key, text);
    },
    removeItem: (key): void => {
      texts.delete(key);
    },
  };
}

const DAY_MS = 24 * 3600 * 1000;

void test('the page takes the usual level, or a lower one for a week', () => {
  const own = store();
  assert.equal(chosenTier(own, DAY_MS), 'high');
  assert.equal(keepTier(own, 'medium', DAY_MS), true);
  assert.equal(chosenTier(own, 7 * DAY_MS), 'medium');
  assert.equal(chosenTier(own, 9 * DAY_MS), 'high');
  forget(own);
  assert.equal(chosenTier(own, DAY_MS), 'high');
  assert.deepEqual([below('high'), below('low')], ['medium', undefined]);
});

void test('nothing is made of what another page kept, or of a browser that keeps nothing', () => {
  const own = store();
  own.setItem('mjk-quality', 'grand 5');
  assert.equal(chosenTier(own, 6), 'high');
  const refuse = (): never => {
    throw new Error('refused');
  };
  const refusing = { getItem: refuse, setItem: refuse, removeItem: refuse };
  assert.equal(chosenTier(refusing, 0), 'high');
  assert.equal(keepTier(refusing, 'low', 0), false);
  forget(refusing);
});
