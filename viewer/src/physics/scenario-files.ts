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

/** What the files say of themselves, which the engine reads. */
export interface FileReader {
  /** The airframe file a scenario names, relative to the scenario's own file. */
  airframeFile(scenarioToml: string): string;
  /** What the aircraft in an airframe file is called. */
  airframeName(airframeToml: string): string;
}

/** One aircraft and the scenarios that fly it. */
export interface AircraftScenarios {
  readonly aircraft: string;
  readonly scenarios: readonly string[];
}

/** Every scenario in `files`, by the aircraft it flies, both in alphabetical order. */
export function scenariosByAircraft(
  files: Files,
  reader: FileReader,
): readonly AircraftScenarios[] {
  const groups = new Map<string, readonly string[]>();
  for (const name of scenarioNames(files)) {
    const relative = reader.airframeFile(scenarioText(files, name));
    const aircraft = reader.airframeName(airframeText(files, name, relative));
    groups.set(aircraft, [...(groups.get(aircraft) ?? []), name]);
  }
  return [...groups]
    .map(([aircraft, scenarios]) => ({ aircraft, scenarios }))
    .sort((a, b) => a.aircraft.localeCompare(b.aircraft, 'en'));
}

/** The file at `relative`, the path that `scenario` gives from its own folder; `kind` is for the error. */
function named(files: Files, scenario: string, relative: string, kind: string): string {
  const { pathname } = new URL(relative, `file://${FOLDER}${scenario}`);
  const text = Object.hasOwn(files, pathname) ? files[pathname] : undefined;
  if (text === undefined) {
    throw new Error(`The scenario's ${kind} file, ${relative}, is not built into the page.`);
  }
  return text;
}

/** The text of the airframe file at `relative`, the path that `scenario` gives from its own folder. */
export function airframeText(files: Files, scenario: string, relative: string): string {
  return named(files, scenario, relative, 'airframe');
}

/** The address of the terrain file at `relative`, as `airframeText`. */
export function terrainAddress(files: Files, scenario: string, relative: string): string {
  return named(files, scenario, relative, 'terrain');
}

/** The address of the terrain file at `path`, wherever it was when the flight was recorded: its name counts. */
export function terrainCalled(files: Files, path: string): string {
  const name = path.split('/').at(-1) ?? path;
  const found = Object.entries(files).find(([own]) => own.endsWith(`/${name}`));
  if (found === undefined) {
    throw new Error(`The flight's terrain file, ${name}, is not built into the page.`);
  }
  return found[1];
}
