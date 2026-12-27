/** What the page's address asks for, and the files that answer it (#34). */
import assert from 'node:assert/strict';
import { test } from 'node:test';

import {
  airframeText,
  scenarioText,
  scenariosByAircraft,
} from '../../src/physics/scenario-files.ts';

const FILES = {
  '/scenarios/square.toml': 'square text',
  '/scenarios/hover.toml': 'hover text',
  '/scenarios/fixed-wing/route.toml': 'route text',
  '/airframes/quad.toml': 'quad text',
};

void test('a scenario and its airframe are found', () => {
  assert.equal(scenarioText(FILES, 'hover'), 'hover text');
  assert.equal(airframeText(FILES, 'hover', '../airframes/quad.toml'), 'quad text');
  assert.equal(scenarioText(FILES, 'fixed-wing/route'), 'route text');
  assert.equal(airframeText(FILES, 'fixed-wing/route', '../../airframes/quad.toml'), 'quad text');
});

void test('a name that is not there is refused, with the names that are', () => {
  assert.throws(
    () => scenarioText(FILES, 'hovr'),
    /"hovr"\. Choose one of: fixed-wing\/route, hover, square\./,
  );
  assert.throws(() => scenarioText(FILES, '../airframes/quad'), /no scenario/);
  assert.throws(
    () => airframeText(FILES, 'hover', 'quad.toml'),
    /quad\.toml, is not built into the page/,
  );
});

void test('the scenarios are listed by the aircraft they fly, in order', () => {
  const files = { ...FILES, '/airframes/wing.toml': 'wing text' };
  const reader = {
    airframeFile: (text: string): string =>
      text === 'route text' ? '../../airframes/wing.toml' : '../airframes/quad.toml',
    airframeName: (text: string): string => (text === 'wing text' ? 'A wing' : 'Quadrotor'),
  };
  assert.deepEqual(scenariosByAircraft(files, reader), [
    { aircraft: 'A wing', scenarios: ['fixed-wing/route'] },
    { aircraft: 'Quadrotor', scenarios: ['hover', 'square'] },
  ]);
});
