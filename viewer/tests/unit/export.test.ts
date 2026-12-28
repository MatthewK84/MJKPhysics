/** Films of flights (#70), without a browser to draw or to encode them. */
import assert from 'node:assert/strict';
import { test } from 'node:test';

import { framesIn, shoot } from '../../src/replay/export.ts';
import type { Order, Run, Taker } from '../../src/replay/export.ts';
import { webm } from '../../src/replay/webm.ts';
import type { Chunk, FilmInfo } from '../../src/replay/webm.ts';
import { elements, inside, pictureTimes, tagsOf, whole } from '../ebml.ts';

const INFO: FilmInfo = {
  codec: 'V_VP9',
  width: 1280,
  height: 720,
  framesPerSecond: 30,
  durationMs: 5000,
  tags: { FINGERPRINT: 'cafe', TITLE: 'hover' },
};

const SEGMENT = 0x18538067;
const CLUSTER = 0x1f43b675;

/** 150 pictures, of which each 60th stands on its own. */
function chunks(): readonly Chunk[] {
  return Array.from({ length: 150 }, (_, index) => ({
    timeMs: (1000 * index) / 30,
    isKey: index % 60 === 0,
    bytes: new Uint8Array([index, 7, 7]),
  }));
}

async function bytesOf(blob: Blob): Promise<Uint8Array> {
  return new Uint8Array(await blob.arrayBuffer());
}

await test('a file has every picture, in order and at its time', async () => {
  const file = await bytesOf(webm(INFO, chunks()));
  assert.deepEqual(
    elements(file).map(({ id }) => id),
    [0x1a45dfa3, SEGMENT],
  );
  assert.equal(elements(file).at(-1)?.to, file.length);
  assert.deepEqual(
    pictureTimes(file),
    chunks().map(({ timeMs }) => Math.round(timeMs)),
  );
  const blocks = inside(file, [SEGMENT, CLUSTER, 0xa3]);
  assert.deepEqual(
    blocks.map((block) => [block[0], block[3], block[4]]),
    chunks().map(({ isKey }, index) => [0x81, isKey ? 0x80 : 0, index]),
  );
});

await test('a file says what it is a film of', async () => {
  const file = await bytesOf(webm(INFO, chunks()));
  assert.deepEqual(tagsOf(file), INFO.tags);
  const [duration] = inside(file, [SEGMENT, 0x1549a966, 0x4489]);
  assert.ok(duration);
  assert.equal(new DataView(duration.buffer, duration.byteOffset).getFloat64(0), 5000);
  const video = [SEGMENT, 0x1654ae6b, 0xae, 0xe0];
  const size = [0xb0, 0xba].map((id) => inside(file, [...video, id]).map(whole));
  assert.deepEqual(size, [[1280], [720]]);
});

await test('a player finds each part of the film from the list at its end', async () => {
  const file = await bytesOf(webm(INFO, chunks()));
  const segment = elements(file)[1];
  assert.ok(segment);
  const parts = elements(segment.body);
  const at = (id: number): readonly number[] =>
    parts.filter((part) => part.id === id).map((part) => part.at);
  const list = inside(segment.body, [0x114d9b74, 0x4dbb, 0x53ac]).map(whole);
  assert.deepEqual(list, at(0x1c53bb6b));
  const points = inside(segment.body, [0x1c53bb6b, 0xbb]);
  assert.deepEqual(
    points.flatMap((point) => inside(point, [0xb3]).map(whole)),
    [0, 2000, 4000],
  );
  assert.deepEqual(
    points.flatMap((point) => inside(point, [0xb7, 0xf1]).map(whole)),
    at(CLUSTER),
  );
});

await test('a film that does not begin with a whole picture is refused', () => {
  assert.throws(() => webm(INFO, []), RangeError);
  assert.throws(() => webm(INFO, chunks().slice(1)), RangeError);
});

await test('a film ends with the flight, or less than a picture before', () => {
  assert.equal(framesIn(0, 30), 1);
  assert.equal(framesIn(1000, 30), 31);
  assert.equal(framesIn(999, 30), 30);
  assert.equal(framesIn(36_000, 60), 2161);
  for (let lengthMs = 1; lengthMs < 5000; lengthMs += 1) {
    const last = ((framesIn(lengthMs, 60) - 1) * 1000) / 60;
    assert.ok(last <= lengthMs + 1e-6 && last > lengthMs - 1000 / 60, String(lengthMs));
  }
});

/** What was drawn, and which pictures were taken. */
interface Shot {
  readonly drawn: number[];
  readonly taken: number[];
}

/** Films 200 ms at 50 pictures a second, stopped after `most` of them. */
async function filmed(most: number, slow: () => Promise<void>): Promise<Shot> {
  const [drawn, taken]: [number[], number[]] = [[], []];
  const stop = new AbortController();
  const run: Run = {
    lengthMs: 200,
    draw: (flightMs) => {
      drawn.push(flightMs);
    },
  };
  const order: Order = {
    format: { width: 2, height: 2, framesPerSecond: 50 },
    signal: stop.signal,
    progress: (count) => {
      if (count === most) {
        stop.abort(new Error('stopped'));
      }
    },
  };
  const taker: Taker = {
    ready: slow,
    take: () => {
      taken.push(drawn.at(-1) ?? NaN);
    },
  };
  const shot = { drawn, taken };
  await shoot(run, order, taker, slow).catch((error: unknown) => {
    assert.match(String(error), /stopped/);
  });
  return shot;
}

await test('each picture is of its own moment, however long the last one took', async () => {
  const moments = Array.from({ length: 11 }, (_, index) => 20 * index);
  let calls = 0;
  const uneven = async (): Promise<void> => {
    calls += 1;
    await new Promise((resolve) => setTimeout(resolve, calls % 7 === 0 ? 12 : 0));
  };
  const { drawn, taken } = await filmed(Infinity, uneven);
  assert.deepEqual(taken, moments);
  // Before the first, it draws where the flight begins until the edges have settled.
  const before = drawn.slice(0, -moments.length);
  assert.ok(before.length >= 32);
  assert.ok(before.every((timeMs) => timeMs === 0));
});

await test('a film can be stopped', async () => {
  const { taken } = await filmed(3, async () => Promise.resolve());
  assert.deepEqual(taken, [0, 20, 40]);
});
