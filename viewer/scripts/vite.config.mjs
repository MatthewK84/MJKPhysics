// @ts-check
// The viewer's build: `npm run dev` serves it while you work, `npm run build` writes dist/.
import path from 'node:path';
import { fileURLToPath } from 'node:url';

import { defineConfig } from 'vite';

const VIEWER = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '..');

export default defineConfig({
  root: VIEWER,
  // Relative addresses, so the page works in any folder of a site (#83).
  base: './',
  // The example scenarios and airframes are outside this folder, and are built into the page.
  server: { fs: { allow: ['..'] } },
  build: {
    target: 'es2022',
    // three.js is one library; splitting it would only add requests.
    chunkSizeWarningLimit: 1000,
  },
  worker: { format: 'es' },
});
