/** The addresses of the models in `airframes/models/`, which Vite puts beside the page. */
import type { ModelFiles } from './model.ts';

const MODELS = import.meta.glob<string>('../../../airframes/models/*.glb', {
  query: '?url',
  import: 'default',
  eager: true,
});

/** Every model's address, by file name. A model is fetched only when an airframe names it. */
export function modelFiles(): ModelFiles {
  return Object.fromEntries(
    Object.entries(MODELS).map(([path, url]) => [path.slice(path.lastIndexOf('/') + 1), url]),
  );
}
