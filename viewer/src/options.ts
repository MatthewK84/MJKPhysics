/** What the page's address asks for, such as `?scenario=hover&graphics=webgl2`. */
export interface Options {
  readonly scenario: string;
  /** Draw with WebGL2 even where the browser has WebGPU, to compare the two. */
  readonly forceWebGl2: boolean;
  /** The time of day, by name. */
  readonly light: string;
  /** Show the flight standing still at this many seconds, instead of flying it. */
  readonly pauseAtS: number | undefined;
  /** How long the camera's shutter is open, in seconds, if not as the time of day has it. */
  readonly shutterS: number | undefined;
  /** How long the camera takes to read a picture from top to bottom, in seconds. */
  readonly readoutS: number;
}

const DEFAULT_SCENARIO = 'square';
const DEFAULT_LIGHT = 'afternoon';
/** Longer than any video camera takes. */
const SLOWEST_READOUT_MS = 100;

function seconds(text: string): number {
  const value = Number(text);
  if (text.trim() === '' || !Number.isFinite(value) || value < 0) {
    throw new Error(`"at" must be a number of seconds from 0, not "${text}"`);
  }
  return value;
}

/** A shutter time written as photographers do: 500 is 1/500 s. */
function shutter(text: string): number {
  const value = Number(text);
  if (!Number.isFinite(value) || value < 1) {
    throw new Error(`"shutter" must be a number from 1, such as 500 for 1/500 s, not "${text}"`);
  }
  return 1 / value;
}

/** A readout time in milliseconds. */
function readout(text: string): number {
  const value = Number(text);
  if (text.trim() === '' || !(value >= 0 && value <= SLOWEST_READOUT_MS)) {
    const range = `from 0 to ${String(SLOWEST_READOUT_MS)}`;
    throw new Error(`"readout" must be a number of milliseconds ${range}, not "${text}"`);
  }
  return value / 1000;
}

/** Reads the options from the address's query. Throws if a number makes no sense. */
export function readOptions(query: string): Options {
  const values = new URLSearchParams(query);
  const [at, open, read] = ['at', 'shutter', 'readout'].map(
    (name) => values.get(name) ?? undefined,
  );
  return {
    scenario: values.get('scenario') ?? DEFAULT_SCENARIO,
    forceWebGl2: values.get('graphics') === 'webgl2',
    light: values.get('light') ?? DEFAULT_LIGHT,
    pauseAtS: at === undefined ? undefined : seconds(at),
    shutterS: open === undefined ? undefined : shutter(open),
    readoutS: read === undefined ? 0 : readout(read),
  };
}
