/** The levels of quality, what drawing takes, and the benchmark's results (#71). */
import assert from 'node:assert/strict';
import { test } from 'node:test';

import { Patience } from '../../src/benchmark/patience.ts';
import { STEPS, addressOfStep } from '../../src/benchmark/plan.ts';
import { COLUMNS, cellsOf, textOf } from '../../src/benchmark/results.ts';
import { readOptions } from '../../src/options.ts';
import { SpanReader, spansOf } from '../../src/quality/pass-spans.ts';
import type { PassSpan } from '../../src/quality/pass-spans.ts';
import { BusyTime, PassTimes, partOf } from '../../src/quality/pass-times.ts';
import { graphicsMs, isDrawingReport, meanOf } from '../../src/quality/report.ts';
import type { DrawingReport } from '../../src/quality/report.ts';
import { TIERS, qualityOf, tierCalled } from '../../src/quality/tiers.ts';
import { EFFECT_NAMES, effectsCalled, has, without } from '../../src/picture/names.ts';
import { Stillness } from '../../src/quality/stillness.ts';
import { Unfinished, doneOf } from '../../src/quality/unfinished.ts';

const REPORT: DrawingReport = {
  kind: 'drawing',
  graphics: 'WebGPU',
  width: 1920,
  height: 1080,
  framesPerSecond: 60,
  slowestMs: 17,
  processorMs: 2,
  passes: [
    { name: 'Scene', gpuMs: 4 },
    { name: 'Shadows', gpuMs: 2 },
  ],
};

void test('each level asks for at least as much as the one below', () => {
  assert.deepEqual(TIERS.map(tierCalled), TIERS);
  const levels = TIERS.map(qualityOf);
  for (const [index, level] of levels.entries()) {
    const below = levels[Math.max(index - 1, 0)] ?? level;
    const ways = ['rough', 'samples', 'history'];
    assert.ok(ways.indexOf(level.edges) >= ways.indexOf(below.edges));
    assert.ok(level.occlusionSamples >= below.occlusionSamples);
    assert.ok(Number(level.glare) >= Number(below.glare));
    assert.ok(level.maxPixelRatio >= below.maxPixelRatio);
    assert.ok(level.shadowPoints >= below.shadowPoints);
    assert.ok(level.shadowEndsM.length >= below.shadowEndsM.length);
    assert.deepEqual(
      level.shadowEndsM,
      level.shadowEndsM.toSorted((one, other) => one - other),
    );
  }
});

void test('every pass belongs to a part of the picture', () => {
  assert.equal(partOf(''), 'Scene');
  assert.equal(partOf('Shadow Map [ ID: 5 ]'), 'Shadows');
  assert.equal(partOf('Output Color Transform'), 'Output');
  assert.equal(partOf('Bloom [ Blur Vertical - 3 ]'), 'Glare');
  assert.equal(partOf('Outline'), 'Outline');
});

void test('the times are means over the pictures, the longest first, and start again', () => {
  const times = new PassTimes();
  assert.deepEqual(times.take(), []);
  times.add('Shadows', 1);
  times.add('Shadows', 2);
  times.add('Scene', 9);
  assert.deepEqual(times.take(), [], 'no picture is counted yet');
  for (const part of ['Shadows', 'Shadows', 'Scene', 'Scene']) {
    times.add(part, 3);
  }
  times.count(2);
  assert.deepEqual(times.take(), [
    { name: 'Shadows', gpuMs: 3 },
    { name: 'Scene', gpuMs: 3 },
  ]);
  assert.deepEqual(times.take(), []);
});

/** Passes called a, b and so on, from their starts and ends. */
function spans(...moments: readonly (readonly [number, number])[]): readonly PassSpan[] {
  return moments.map(([startMs, endMs], index) => ({
    pass: String.fromCharCode(97 + index),
    startMs,
    endMs,
  }));
}

/** What `busy` shares among them, in the order of their starts. */
function shared(busy: BusyTime, ...moments: readonly (readonly [number, number])[]): string {
  return busy
    .share(spans(...moments))
    .map(({ pass, gpuMs }) => `${pass} ${String(gpuMs)}`)
    .join(', ');
}

void test('what the graphics card does at once counts once', () => {
  // One after another, and with a rest between.
  assert.equal(shared(new BusyTime(), [10, 14], [14, 15], [20, 22]), 'a 4, b 1, c 2');
  // Each begins before the last is done, as on the cards of phones and of Apple's computers.
  assert.equal(shared(new BusyTime(), [10, 14], [11, 16], [12, 19]), 'a 4, b 2, c 3');
  // One within another, and out of order.
  assert.equal(shared(new BusyTime(), [12, 13], [10, 20], [19, 21]), 'b 10, a 0, c 1');
  // Without a time.
  assert.equal(shared(new BusyTime(), [0, 0], [10, 9], [10, 12]), 'c 2');
});

void test('nor does the end of one picture count again for the next', () => {
  const busy = new BusyTime();
  assert.equal(shared(busy, [100, 110]), 'a 10');
  assert.equal(shared(busy), '');
  assert.equal(shared(busy, [105, 112], [111, 118]), 'a 2, b 6');
  assert.equal(shared(busy, [5, 9]), 'a 4', "the card's clock began again");
});

/** A graphics card that has written `moments`, for three.js that has asked for them if `isAsked`. */
function backend(
  moments: BigUint64Array,
  isAsked: boolean,
): readonly [object, () => Promise<void>] {
  const queryOffsets = new Map([
    ['r:1:f1', 0],
    ['r:2:f1', 2],
  ]);
  const buffer = {
    mapAsync: async (): Promise<void> => Promise.resolve(),
    getMappedRange: (offset: number, size: number): ArrayBufferLike =>
      moments.buffer.slice(offset, offset + size),
    unmap: (): void => undefined,
  };
  const encoder = { copyBufferToBuffer: (): void => undefined, finish: (): object => ({}) };
  const device = {
    createBuffer: (): object => buffer,
    createCommandEncoder: (): object => encoder,
    queue: { submit: (): void => undefined },
  };
  const ask = async (): Promise<void> => {
    if (isAsked) {
      queryOffsets.clear();
    }
    return Promise.resolve();
  };
  const timestampQueryPool = { render: { queryOffsets, resolveBuffer: {} }, compute: null };
  return [{ isWebGPUBackend: true, device, timestampQueryPool }, ask];
}

void test('the moments of each pass are read from what three.js asked for', async () => {
  const moments = new BigUint64Array([5_000_000n, 7_500_000n, 6_000_000n, 9_000_000n]);
  const [graphics, ask] = backend(moments, true);
  const reader = SpanReader.of(graphics);
  assert.deepEqual(await reader?.read('render', ask), [
    { pass: 'r:1:f1', startMs: 5, endMs: 7.5 },
    { pass: 'r:2:f1', startMs: 6, endMs: 9 },
  ]);
  assert.deepEqual(await reader?.read('compute', ask), [], 'there were none of that kind');
  const [busy, late] = backend(moments, false);
  assert.deepEqual(await SpanReader.of(busy)?.read('render', late), [], 'three.js still waits');
  assert.equal(SpanReader.of({ isWebGLBackend: true }), undefined);
  assert.deepEqual(spansOf(new Map([['a', 4]]), moments), [{ pass: 'a', startMs: 0, endMs: 0 }]);
});

void test('several seconds make one report', () => {
  const other = {
    ...REPORT,
    framesPerSecond: 50,
    slowestMs: 40,
    processorMs: 4,
    passes: [{ name: 'Scene', gpuMs: 6 }],
  };
  const untimed = { ...REPORT, framesPerSecond: 40, processorMs: 3, passes: [] };
  assert.deepEqual(meanOf([REPORT, other, untimed]), {
    ...REPORT,
    framesPerSecond: 50,
    slowestMs: 40,
    processorMs: 3,
    passes: [
      { name: 'Scene', gpuMs: 5 },
      { name: 'Shadows', gpuMs: 1 },
    ],
  });
  assert.equal(meanOf([]), undefined);
  assert.equal(meanOf([untimed])?.passes, undefined);
});

void test('a time that is not known is not called zero', () => {
  assert.equal(graphicsMs(REPORT), 6);
  assert.equal(graphicsMs({ passes: [] }), undefined);
  assert.equal(graphicsMs({ passes: undefined }), undefined);
});

void test('only a report is taken for one', () => {
  assert.ok(isDrawingReport(REPORT));
  for (const message of [null, undefined, 'drawing', {}, { kind: 'other' }]) {
    assert.ok(!isDrawingReport(message));
  }
});

void test('the benchmark draws every level at one size, in views that exist', () => {
  assert.equal(new Set(STEPS.map(({ tier, view }) => `${tier} ${view.name}`)).size, STEPS.length);
  for (const step of STEPS) {
    const options = readOptions(addressOfStep(step, 'webgl2').replace('./index.html', ''));
    assert.equal(options.tier, step.tier);
    assert.deepEqual(options.size, { width: 1920, height: 1080 });
    assert.ok(options.timing && options.forceWebGl2 && !options.instruments);
    assert.ok(!readOptions(addressOfStep(step, null).split('html')[1] ?? '').forceWebGl2);
  }
});

void test('a result says whether 60 pictures a second were drawn', () => {
  const [step] = STEPS;
  assert.ok(step !== undefined);
  const verdict = (change: Partial<DrawingReport>): string | undefined =>
    cellsOf({ step, report: { ...REPORT, ...change } })[COLUMNS.indexOf('60 fps')];
  assert.equal(verdict({}), 'yes');
  assert.equal(verdict({ framesPerSecond: 59.4 }), 'yes', 'as many as the screen shows');
  assert.equal(verdict({ framesPerSecond: 58 }), 'no');
  // What parts of a picture take does not say how many are drawn.
  assert.equal(verdict({ framesPerSecond: 120, passes: [{ name: 'Scene', gpuMs: 40 }] }), 'yes');
  assert.equal(verdict({ passes: undefined }), 'yes');
});

void test('the results are a table, with a row for what did not draw', () => {
  const [step] = STEPS;
  assert.ok(step !== undefined);
  const results = [
    { step, report: REPORT },
    { step, reason: 'Failed, The browser\nstopped | the graphics' },
    { step, reason: '' },
  ];
  const text = textOf(['Graphics: WebGPU'], results);
  assert.ok(text.startsWith('- Graphics: WebGPU\n\n| Quality | View |'));
  assert.ok(
    text.includes(
      '| low | Quadrotor, chase | 60 | 17 | 2.0 | 6.0 | yes | Scene 4.0, Shadows 2.0 |',
    ),
  );
  const nothing = '| low | Quadrotor, chase | – | – | – | – | – | Nothing was drawn: ';
  assert.ok(text.includes(`${nothing}Failed, The browser stopped the graphics |`));
  assert.ok(text.includes(`${nothing}the viewer said nothing |`));
  for (const result of results) {
    assert.equal(cellsOf(result).length, COLUMNS.length);
  }
});

void test('the benchmark gives up on a step that is silent, but not on a page that is paused', () => {
  const patience = new Patience();
  const watch = (fromMs: number, toMs: number): void => {
    for (let timeMs = fromMs; timeMs <= toMs; timeMs += 100) {
      patience.repaint(timeMs);
    }
  };
  watch(5_000, 34_000);
  assert.equal(patience.isOver, false);
  patience.heard();
  watch(34_100, 60_000);
  assert.equal(patience.isOver, false, 'a report came');
  watch(600_000, 602_000);
  assert.equal(patience.isOver, false, 'the page was hidden for nine minutes');
  watch(602_100, 604_000);
  assert.equal(patience.isOver, true);
});

void test('no more than three pictures wait for the graphics card', async () => {
  const waiting: (() => void)[] = [];
  const onSubmittedWorkDone = async (): Promise<void> =>
    new Promise((resolve) => {
      waiting.push(resolve);
    });
  const unfinished = new Unfinished(doneOf({ device: { queue: { onSubmittedWorkDone } } }));
  for (let picture = 0; picture < 3; picture += 1) {
    assert.equal(unfinished.isFull, false);
    unfinished.add();
  }
  assert.equal(unfinished.isFull, true);
  waiting[0]?.();
  await new Promise(setImmediate);
  assert.equal(unfinished.isFull, false);
});

void test('a lost graphics card, and one that says nothing, keep no picture waiting', async () => {
  const lost = new Unfinished(async () => Promise.reject(new Error('lost')));
  const silent = new Unfinished(doneOf({ device: null }));
  for (let picture = 0; picture < 5; picture += 1) {
    lost.add();
    silent.add();
    await new Promise(setImmediate);
    assert.deepEqual([lost.isFull, silent.isFull], [false, false]);
  }
});

void test('a flight that stands still is drawn until it looks its best, and again when something changes', () => {
  const stillness = new Stillness(3);
  const drawn = (numbers: readonly number[], pictures: number): number =>
    Array.from({ length: pictures }, () => stillness.isStill(numbers)).filter((still) => !still)
      .length;
  assert.equal(drawn([1, 2], 10), 3);
  assert.equal(drawn([1, 2.5], 10), 3);
  assert.equal(drawn([1, 2.5, 0], 10), 3);
  // A number that is none is like itself, so that it does not keep the graphics card busy.
  assert.equal(drawn([Number.NaN], 10), 3);
  stillness.stir();
  assert.equal(drawn([Number.NaN], 10), 3);
  // A flight that goes on is drawn every time.
  for (let moment = 0; moment < 10; moment += 1) {
    assert.equal(stillness.isStill([moment]), false);
  }
});

void test('each effect can be left out, and leaving out what a level lacks changes nothing', () => {
  const [low, high] = [qualityOf('low'), qualityOf('high')];
  for (const name of EFFECT_NAMES) {
    assert.equal(has(high, name), true, name);
    const rest = without(high, [name]);
    assert.deepEqual(
      EFFECT_NAMES.filter((other) => !has(rest, other)),
      [name],
    );
  }
  assert.deepEqual(without(low, EFFECT_NAMES), low);
  assert.deepEqual(effectsCalled('glare,focus'), ['glare', 'focus']);
  assert.deepEqual([effectsCalled(null), effectsCalled('')], [[], []]);
  assert.throws(() => effectsCalled('glare,bloom'), /no effect called "bloom".*fringes/);
});
