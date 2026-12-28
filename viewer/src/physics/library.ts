/**
 * The example scenarios and airframes, built into the page by Vite.
 *
 * Each folder has its own search. One search over both would start from the folder that holds them,
 * and read all of the repository's build output on the way.
 */
import type { Files } from './scenario-files.ts';

const SCENARIOS = import.meta.glob<string>('../../../scenarios/**/*.toml', {
  query: '?raw',
  import: 'default',
  eager: true,
});

const AIRFRAMES = import.meta.glob<string>('../../../airframes/*.toml', {
  query: '?raw',
  import: 'default',
  eager: true,
});

/** Terrain files are too big to build in: these are their addresses. */
const TERRAINS = import.meta.glob<string>('../../../terrain/*.terrain', {
  query: '?url',
  import: 'default',
  eager: true,
});

/** From this file to the repository's root. */
const TO_ROOT = '../../..';

function fromRoot(found: Readonly<Record<string, string>>): Files {
  return Object.fromEntries(
    Object.entries(found).map(([path, text]) => [path.slice(TO_ROOT.length), text]),
  );
}

/** Every scenario and airframe file, by path from the repository's root. */
export function builtInFiles(): Files {
  return fromRoot({ ...SCENARIOS, ...AIRFRAMES });
}

/** The address of every terrain file, by path from the repository's root. */
export function terrainAddresses(): Files {
  return fromRoot(TERRAINS);
}
