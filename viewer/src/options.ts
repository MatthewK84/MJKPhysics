/** What the page's address asks for, such as `?scenario=hover&graphics=webgl2`. */
export interface Options {
  readonly scenario: string;
  /** Draw with WebGL2 even where the browser has WebGPU, to compare the two. */
  readonly forceWebGl2: boolean;
}

const DEFAULT_SCENARIO = 'square';

/** Reads the options from the address's query. */
export function readOptions(query: string): Options {
  const values = new URLSearchParams(query);
  return {
    scenario: values.get('scenario') ?? DEFAULT_SCENARIO,
    forceWebGl2: values.get('graphics') === 'webgl2',
  };
}
