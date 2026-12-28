/** The example scenarios, with the files that they name. */
import { readFileSync, readdirSync } from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

import { loadEngine } from '../src/engine.ts';
import type { Engine } from '../src/engine.ts';

export const ROOT = fileURLToPath(new URL('../../', import.meta.url));
const SCENARIOS = path.join(ROOT, 'scenarios');

/** Every file in `scenarios/`, by its path from there. */
export const EXAMPLES: readonly string[] = readdirSync(SCENARIOS, {
  recursive: true,
  encoding: 'utf8',
}).filter((name) => name.endsWith('.toml'));

export const engine: Engine = await loadEngine(
  readFileSync(path.join(ROOT, 'viewer/src/wasm/mjk_wasm_bg.wasm')),
);

interface Example {
  readonly file: string;
  readonly scenario: string;
  readonly airframe: string;
  readonly terrain: Uint8Array | undefined;
}

/** What the scenario called `name` needs to fly. */
export function example(name: string): Example {
  const file = path.join(SCENARIOS, name);
  const scenario = readFileSync(file, 'utf8');
  const beside = (relative: string): string => path.join(path.dirname(file), relative);
  const terrain = engine.terrainFile(scenario);
  return {
    file,
    scenario,
    airframe: readFileSync(beside(engine.airframeFile(scenario)), 'utf8'),
    terrain: terrain === undefined ? undefined : readFileSync(beside(terrain)),
  };
}
