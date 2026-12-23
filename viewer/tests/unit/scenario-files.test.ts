/** What the page's address asks for, and the files that answer it (#34). */
import assert from 'node:assert/strict';
import { test } from 'node:test';

import { airframeText, scenarioText } from '../../src/physics/scenario-files.ts';

const FILES = {
  '/scenarios/square.toml': 'square text',
  '/scenarios/hover.toml': 'hover text',
  '/airframes/quad.toml': 'quad text',
};

void test('a scenario and its airframe are found', () => {
  assert.equal(scenarioText(FILES, 'hover'), 'hover text');
  assert.equal(airframeText(FILES, '../airframes/quad.toml'), 'quad text');
});

void test('a name that is not there is refused, with the names that are', () => {
  assert.throws(() => scenarioText(FILES, 'hovr'), /"hovr"\. Choose one of: hover, square\./);
  assert.throws(() => scenarioText(FILES, '../airframes/quad'), /no scenario/);
  assert.throws(() => airframeText(FILES, 'quad.toml'), /quad\.toml, is not built into the page/);
});
