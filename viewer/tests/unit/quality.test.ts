/** The levels of quality, what drawing takes, and the benchmark's results (#71). */
import assert from 'node:assert/strict';
import { test } from 'node:test';

import { STEPS, addressOfStep } from '../../src/benchmark/plan.ts';
import { COLUMNS, cellsOf, textOf } from '../../src/benchmark/results.ts';
import { readOptions } from '../../src/options.ts';
import { PassTimes, partOf } from '../../src/quality/pass-times.ts';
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

void test('a result says whether both the processor and the graphics card keep up', () => {
  const [step] = STEPS;
  assert.ok(step !== undefined);
  const verdict = (change: Partial<DrawingReport>): string | undefined =>
    cellsOf({ step, report: { ...REPORT, ...change } })[COLUMNS.indexOf('60 fps')];
  assert.equal(verdict({}), 'yes');
  assert.equal(verdict({ processorMs: 17 }), 'no');
  assert.equal(verdict({ passes: [{ name: 'Scene', gpuMs: 17 }] }), 'no');
  assert.equal(verdict({ passes: undefined }), 'not known');
});

void test('the results are a table, with a row for what did not draw', () => {
  const [step] = STEPS;
  assert.ok(step !== undefined);
  const results = [
    { step, report: REPORT },
    { step, report: undefined },
  ];
  const text = textOf(['Graphics: WebGPU'], results);
  assert.ok(text.startsWith('- Graphics: WebGPU\n\n| Quality | View |'));
  assert.ok(
    text.includes(
      '| low | Quadrotor, chase | 60 | 17 | 2.0 | 6.0 | yes | Scene 4.0, Shadows 2.0 |',
    ),
  );
  assert.ok(text.includes('| low | Quadrotor, chase | – | – | – | – | – | Nothing was drawn |'));
  for (const result of results) {
    assert.equal(cellsOf(result).length, COLUMNS.length);
  }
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
