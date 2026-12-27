/**
 * The site as GitHub Pages serves it, the book with the demo in it: `npm run test:demo`, after the
 * book is built and the page is copied into it (.github/workflows/docs.yml).
 */
import path from 'node:path';
import { fileURLToPath } from 'node:url';

import { defineConfig } from '@playwright/test';

const HERE = path.dirname(fileURLToPath(import.meta.url));
/** The site is not at its host's root, so an address that thinks it is would not be found. */
const FOLDER = '/MJKPhysics/';
const ADDRESS = `http://localhost:4175${FOLDER}`;

export default defineConfig({
  testDir: HERE,
  outputDir: path.join(HERE, '../../dist/test-results'),
  timeout: 120_000,
  expect: { timeout: 30_000 },
  forbidOnly: process.env['CI'] !== undefined,
  workers: 1,
  reporter: 'list',
  use: { baseURL: ADDRESS, viewport: { width: 1280, height: 720 } },
  webServer: {
    command: `npm run preview -- --port 4175 --outDir ../docs/book --base ${FOLDER}`,
    cwd: path.join(HERE, '../..'),
    url: ADDRESS,
    reuseExistingServer: false,
  },
});
