/** The page's address as a link to a flight (#83). */
import assert from 'node:assert/strict';
import { test } from 'node:test';

import {
  addressOf,
  addressOfOpened,
  addressWithQuality,
  addressWithWeather,
  addressWithout,
  linkTo,
  seedOf,
} from '../../src/address.ts';
import { readOptions } from '../../src/options.ts';

const DEMO = 'https://example.org/book/demo/';
const LARGEST = '18446744073709551615';

void test('a seed is a whole number of 64 bits', () => {
  assert.equal(seedOf('0'), 0n);
  assert.equal(seedOf(' 14 '), 14n);
  assert.equal(seedOf(LARGEST), 2n ** 64n - 1n);
  for (const wrong of ['', '-1', '1e3', 'ten', '18446744073709551616', '100000000000000000000']) {
    assert.equal(seedOf(wrong), undefined, wrong);
  }
});

void test('a link says what flies, and keeps how it is looked at', () => {
  const link = linkTo(`${DEMO}?camera=orbit&at=3`, { scenario: 'fixed-wing/x8', seed: 5n });
  assert.equal(link, `${DEMO}?camera=orbit&at=3&scenario=fixed-wing/x8&seed=5`);
  assert.equal(linkTo(DEMO, { scenario: 'hover', seed: 14n }), `${DEMO}?scenario=hover&seed=14`);
});

void test('the page reads its own links', () => {
  const seed = BigInt(LARGEST);
  const read = readOptions(new URL(linkTo(DEMO, { scenario: 'fixed-wing/x8', seed })).search);
  assert.deepEqual([read.scenario, read.seed], ['fixed-wing/x8', seed]);
});

void test('another scenario starts from its beginning with its own seed', () => {
  assert.equal(
    addressOf(`${DEMO}?scenario=hover&seed=5&at=12&light=noon`, 'square'),
    `${DEMO}?scenario=square&light=noon`,
  );
});

void test('a flight from a file has an address in this tab, and any other scenario leaves it', () => {
  const opened = addressOfOpened(`${DEMO}?scenario=hover&seed=5&at=12&camera=path`);
  assert.equal(opened, `${DEMO}?camera=path&flight=opened`);
  assert.equal(addressOf(opened, 'square'), `${DEMO}?camera=path&scenario=square`);
});

void test('other weather is in the address, as a clock shows it', () => {
  const there = addressWithWeather(`${DEMO}?scenario=hover&light=noon`, {
    light: '17:45',
    fog: 'mist',
    clouds: 'broken',
  });
  assert.equal(there, `${DEMO}?scenario=hover&light=17:45&fog=mist&clouds=broken`);
  assert.deepEqual(readOptions(new URL(there).search).weather, {
    hour: 17.75,
    fog: 'mist',
    clouds: 'broken',
  });
});

void test('effects can be left out of the same flight, and come back', () => {
  const plain = addressWithout(`${DEMO}?scenario=hover`, ['motion', 'glare']);
  assert.equal(plain, `${DEMO}?scenario=hover&without=motion,glare`);
  assert.deepEqual(readOptions(new URL(plain).search).left, ['motion', 'glare']);
  assert.equal(addressWithout(plain, []), `${DEMO}?scenario=hover`);
});

void test('another quality shows the same flight', () => {
  assert.equal(
    addressWithQuality(`${DEMO}?scenario=fixed-wing/x8&seed=5&quality=low`, 'ultra'),
    `${DEMO}?scenario=fixed-wing/x8&seed=5&quality=ultra`,
  );
});
