/** The browser tests: `npm run test:browser`, after `npm run build`. */
import path from 'node:path';
import { fileURLToPath } from 'node:url';

import { defineConfig } from '@playwright/test';

const HERE = path.dirname(fileURLToPath(import.meta.url));
const ADDRESS = 'http://localhost:4173/';

export default defineConfig({
  testDir: HERE,
  outputDir: path.join(HERE, '../../dist/test-results'),
  // A flight takes as long as it takes: 20 seconds, on a machine drawing without a graphics card.
  timeout: 120_000,
  forbidOnly: process.env['CI'] !== undefined,
  // One page at a time, so that two flights do not compete for the processor.
  workers: 1,
  reporter: 'list',
  use: { baseURL: ADDRESS, viewport: { width: 640, height: 360 } },
  webServer: {
    command: 'npm run preview',
    cwd: path.join(HERE, '../..'),
    url: ADDRESS,
    reuseExistingServer: false,
  },
});
