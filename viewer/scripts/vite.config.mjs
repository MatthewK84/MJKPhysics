// @ts-check
// The viewer's build: `npm run dev` serves it while you work, `npm run build` writes dist/.
import { readFileSync } from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

import { defineConfig } from 'vite';

const VIEWER = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '..');

/** The fonts' packages. Their license asks that it goes wherever they go. */
const FONTS = ['inter', 'jetbrains-mono'];

/**
 * Puts each font's license beside the page.
 * @returns {import('vite').Plugin}
 */
function fontLicenses() {
  return {
    name: 'font-licenses',
    generateBundle() {
      for (const font of FONTS) {
        const file = path.join(VIEWER, 'node_modules/@fontsource-variable', font, 'LICENSE');
        const source = readFileSync(file, 'utf8');
        this.emitFile({ type: 'asset', fileName: `licenses/${font}.txt`, source });
      }
    },
  };
}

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
    rolldownOptions: {
      input: ['index.html', 'benchmark.html'].map((page) => path.join(VIEWER, page)),
    },
  },
  worker: { format: 'es' },
  plugins: [fontLicenses()],
});
