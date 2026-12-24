/**
 * Compares the viewer's pictures with the ones in expected/: `npm run pictures`, after
 * `npm run build`. Only `npm run pictures:update` changes those.
 */
import path from 'node:path';
import { fileURLToPath } from 'node:url';

import { defineConfig } from '@playwright/test';

const HERE = path.dirname(fileURLToPath(import.meta.url));
const ADDRESS = 'http://localhost:4173/';

export default defineConfig({
  testDir: HERE,
  outputDir: path.join(HERE, '../../dist/test-results'),
  // The same pictures on every computer: CI and the update draw with the same browser, in software.
  snapshotPathTemplate: '{testDir}/expected/{arg}{ext}',
  // A picture that is missing fails, instead of being written and passing the next time.
  updateSnapshots: 'none',
  // Without a graphics card, a picture of the largest page takes up to a minute.
  timeout: 300_000,
  expect: { timeout: 120_000 },
  forbidOnly: process.env['CI'] !== undefined,
  // The smoke check measures time, so it has the processor to itself; then two pictures at a time.
  projects: [
    { name: 'smoke', testMatch: 'smoke.spec.ts' },
    { name: 'pictures', testIgnore: 'smoke.spec.ts', dependencies: ['smoke'] },
  ],
  workers: 2,
  reporter: 'list',
  use: {
    baseURL: ADDRESS,
    viewport: { width: 640, height: 360 },
    // The computer's own settings for the edges of letters would otherwise show in the pictures.
    launchOptions: { args: ['--disable-lcd-text', '--font-render-hinting=none'] },
  },
  webServer: {
    command: 'npm run preview',
    cwd: path.join(HERE, '../..'),
    url: ADDRESS,
    reuseExistingServer: false,
  },
});
