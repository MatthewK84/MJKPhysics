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

/** From this file to the repository's root. */
const TO_ROOT = '../../..';

/** Every scenario and airframe file, by path from the repository's root. */
export function builtInFiles(): Files {
  return Object.fromEntries(
    Object.entries({ ...SCENARIOS, ...AIRFRAMES }).map(([path, text]) => [
      path.slice(TO_ROOT.length),
      text,
    ]),
  );
}
