/** The browser tests: `npm run test:browser`, after `npm run build`. */
import path from 'node:path';
import { fileURLToPath } from 'node:url';

import { defineConfig } from '@playwright/test';

const HERE = path.dirname(fileURLToPath(import.meta.url));
const ADDRESS = 'http://localhost:4173/';
const VIEWER = path.join(HERE, '../..');
/** Serves the pages in bench/, which are not part of the built page. */
const BENCH_PORT = 4174;

export default defineConfig({
  testDir: HERE,
  outputDir: path.join(HERE, '../../dist/test-results'),
  // A flight takes as long as it takes: 20 seconds, on a machine drawing without a graphics card.
  timeout: 120_000,
  // The tests check that a flight is right, not how fast a page starts. Without a graphics card that
  // is 2 seconds on one machine and 6 on a busy one, too near the 5 that Playwright waits by itself.
  expect: { timeout: 30_000 },
  forbidOnly: process.env['CI'] !== undefined,
  // One page at a time, so that two flights do not compete for the processor.
  workers: 1,
  reporter: 'list',
  use: { baseURL: ADDRESS, viewport: { width: 640, height: 360 } },
  webServer: [
    { command: 'npm run preview', cwd: VIEWER, url: ADDRESS, reuseExistingServer: false },
    {
      command: `npm run dev -- --port ${String(BENCH_PORT)} --strictPort`,
      cwd: VIEWER,
      url: `http://localhost:${String(BENCH_PORT)}/tests/browser/bench/index.html`,
      reuseExistingServer: false,
    },
  ],
});
