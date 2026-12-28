/** Takes the book's pictures of the viewer: `npm run screenshots`. */
import path from 'node:path';
import { fileURLToPath } from 'node:url';

import { defineConfig } from '@playwright/test';

const HERE = path.dirname(fileURLToPath(import.meta.url));
const ADDRESS = 'http://localhost:4173/';

export default defineConfig({
  testDir: HERE,
  outputDir: path.join(HERE, '../../dist/test-results'),
  timeout: 900_000,
  expect: { timeout: 60_000 },
  reporter: 'list',
  use: { baseURL: ADDRESS, viewport: { width: 800, height: 502 } },
  webServer: {
    command: 'npm run preview',
    cwd: path.join(HERE, '../..'),
    url: ADDRESS,
    reuseExistingServer: false,
  },
});
