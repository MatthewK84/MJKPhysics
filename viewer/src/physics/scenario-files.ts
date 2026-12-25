/** Finds a scenario's text, and the text of the airframe file it names, among the page's files. */

/** Files built into the page: their text, by path from the repository's root. */
export type Files = Readonly<Record<string, string>>;

const FOLDER = '/scenarios/';
const EXTENSION = '.toml';

/** The names of the scenarios in `files`, in order. */
function scenarioNames(files: Files): readonly string[] {
  return Object.keys(files)
    .filter((path) => path.startsWith(FOLDER) && path.endsWith(EXTENSION))
    .map((path) => path.slice(FOLDER.length, -EXTENSION.length))
    .sort();
}

/** The text of the scenario called `name`. */
export function scenarioText(files: Files, name: string): string {
  const path = `${FOLDER}${name}${EXTENSION}`;
  const text = Object.hasOwn(files, path) ? files[path] : undefined;
  if (text === undefined) {
    throw new Error(
      `There is no scenario called "${name}". Choose one of: ${scenarioNames(files).join(', ')}.`,
    );
  }
  return text;
}

/** The text of the airframe file at `relative`, the path that `scenario` gives from its own folder. */
export function airframeText(files: Files, scenario: string, relative: string): string {
  const { pathname } = new URL(relative, `file://${FOLDER}${scenario}`);
  const text = Object.hasOwn(files, pathname) ? files[pathname] : undefined;
  if (text === undefined) {
    throw new Error(`The scenario's airframe file, ${relative}, is not built into the page.`);
  }
  return text;
}
