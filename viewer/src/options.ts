/** What the page's address asks for, such as `?scenario=hover&graphics=webgl2`. */
export interface Options {
  readonly scenario: string;
  /** Draw with WebGL2 even where the browser has WebGPU, to compare the two. */
  readonly forceWebGl2: boolean;
  /** The time of day, by name. */
  readonly light: string;
  /** Show the flight standing still at this many seconds, instead of flying it. */
  readonly pauseAtS: number | undefined;
}

const DEFAULT_SCENARIO = 'square';
const DEFAULT_LIGHT = 'afternoon';

function seconds(text: string): number {
  const value = Number(text);
  if (text.trim() === '' || !Number.isFinite(value) || value < 0) {
    throw new Error(`"at" must be a number of seconds from 0, not "${text}"`);
  }
  return value;
}

/** Reads the options from the address's query. Throws if `at` is not a time. */
export function readOptions(query: string): Options {
  const values = new URLSearchParams(query);
  const at = values.get('at');
  return {
    scenario: values.get('scenario') ?? DEFAULT_SCENARIO,
    forceWebGl2: values.get('graphics') === 'webgl2',
    light: values.get('light') ?? DEFAULT_LIGHT,
    pauseAtS: at === null ? undefined : seconds(at),
  };
}
