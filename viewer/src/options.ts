import { SEED_RULE, seedOf } from './address.ts';
import { hourOf } from './light/time-of-day.ts';
import type { Weather } from './outdoors.ts';
import { cloudsCalled } from './clouds/cover.ts';
import { fogCalled } from './sky/fog.ts';
import { cameraCalled } from './cameras/names.ts';
import type { Lens, Mounted } from './cameras/fpv.ts';
import type { CameraName } from './cameras/names.ts';
import { overlaysCalled } from './overlays/names.ts';
import type { OverlayName } from './overlays/names.ts';
import { effectsCalled } from './picture/names.ts';
import type { EffectName } from './picture/names.ts';
import { tierCalled } from './quality/tiers.ts';
import type { Tier } from './quality/tiers.ts';

/** What the page's address asks for, such as `?scenario=hover&graphics=webgl2`. */
export interface Options {
  readonly scenario: string;
  /** Fly what was opened from a file in this tab, and not the scenario. */
  readonly opened: boolean;
  /** The seed to fly with, if not the scenario's own. */
  readonly seed: bigint | undefined;
  /** Draw with WebGL2 even where the browser has WebGPU, to compare the two. */
  readonly forceWebGl2: boolean;
  /** The time of day and the fog to begin with. */
  readonly weather: Weather;
  /** Show the flight standing still at this many seconds, instead of flying it. */
  readonly pauseAtS: number | undefined;
  /** How long the camera's shutter is open, in seconds, if not as usual. */
  readonly shutterS: number | undefined;
  /** How long the camera takes to read a picture from top to bottom, in seconds. */
  readonly readoutS: number;
  /** The lens opening as an f-number, if not as usual. */
  readonly aperture: number | undefined;
  /** The distance the lens is focused on, in meters; what flies if there is none. */
  readonly focusM: number | undefined;
  /** The camera to begin with. */
  readonly camera: CameraName;
  readonly mounted: Mounted;
  /** Begin with the instruments and plots. */
  readonly instruments: boolean;
  /** The debug overlays to begin with. */
  readonly overlays: readonly OverlayName[];
  /** How much work goes into a picture; the page chooses if there is none. */
  readonly tier: Tier | undefined;
  /** Always draw every point, also if that takes long. */
  readonly isWhole: boolean;
  /** Effects of that level to leave out. */
  readonly left: readonly EffectName[];
  /** Show what each part of a picture takes. */
  readonly timing: boolean;
  /** The picture's size in points, if it isn't to fit the page. */
  readonly size: { readonly width: number; readonly height: number } | undefined;
}

const DEFAULT_SCENARIO = 'square';
const DEFAULT_LIGHT = 'afternoon';
/** Longer than any video camera takes. */
const SLOWEST_READOUT_MS = 100;
/** As far as lenses that one can buy open and close. */
const WIDEST_APERTURE = 1;
const SMALLEST_APERTURE = 32;
const NEAREST_FOCUS_M = 0.1;
const DEFAULT_CAMERA = 'chase';
const DEFAULT_TILT_DEG = 10;

function seconds(text: string): number {
  const value = Number(text);
  if (text.trim() === '' || !Number.isFinite(value) || value < 0) {
    throw new Error(`"at" must be a number of seconds from 0, not "${text}"`);
  }
  return value;
}

/** The seed of the flight's turbulence, if the address has one. */
function seed(text: string | undefined): bigint | undefined {
  if (text === undefined) {
    return undefined;
  }
  const value = seedOf(text);
  if (value === undefined) {
    throw new Error(`"seed" must be ${SEED_RULE}, not "${text}"`);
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

/** An f-number, such as 2.8. */
function aperture(text: string): number {
  const value = Number(text);
  if (!(value >= WIDEST_APERTURE && value <= SMALLEST_APERTURE)) {
    const range = `from ${String(WIDEST_APERTURE)} to ${String(SMALLEST_APERTURE)}`;
    throw new Error(`"aperture" must be a number ${range}, such as 2.8 for f/2.8, not "${text}"`);
  }
  return value;
}

/** The distance that is sharp. */
function focus(text: string): number {
  const value = Number(text);
  if (!(value >= NEAREST_FOCUS_M && Number.isFinite(value))) {
    const least = String(NEAREST_FOCUS_M);
    throw new Error(`"focus" must be a number of meters from ${least}, not "${text}"`);
  }
  return value;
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

/** The mounted camera's tilt. */
function tilt(text: string): number {
  const value = Number(text);
  if (text.trim() === '' || !(Math.abs(value) <= 90)) {
    throw new Error(`"tilt" must be a number of degrees from -90 to 90, not "${text}"`);
  }
  return value;
}

/** The mounted camera's lens. */
function lens(text: string): Lens {
  if (text !== 'ordinary' && text !== 'fisheye') {
    throw new Error(`"lens" must be ordinary or fisheye, not "${text}"`);
  }
  return text;
}

/** A picture's size, such as 1920x1080. No side is longer than graphics cards draw. */
function pictureSize(text: string): { readonly width: number; readonly height: number } {
  const [width, height] = (/^(\d{2,4})x(\d{2,4})$/.exec(text)?.slice(1) ?? []).map(Number);
  if (width === undefined || height === undefined) {
    throw new Error(`"size" must be a width and height such as 1920x1080, not "${text}"`);
  }
  return { width, height };
}

/** Whether the flight is one that was opened. */
function isOpened(text: string): boolean {
  if (text !== 'opened') {
    throw new Error(`"flight" must be opened, not "${text}"`);
  }
  return true;
}

/** Whether something is shown. */
function isOn(name: string, text: string): boolean {
  if (text !== 'on' && text !== 'off') {
    throw new Error(`"${name}" must be on or off, not "${text}"`);
  }
  return text === 'on';
}

/** Whether every point is drawn, however long it takes. */
function isWhole(text: string): boolean {
  if (text !== 'all' && text !== 'auto') {
    throw new Error(`"points" must be all or auto, not "${text}"`);
  }
  return text === 'all';
}

/** What `read` makes of `text`, or `otherwise` if the address has none. */
function given<T, U>(text: string | undefined, read: (text: string) => T, otherwise: U): T | U {
  return text === undefined ? otherwise : read(text);
}

/** Reads the options from the address's query. Throws if a number makes no sense. */
export function readOptions(query: string): Options {
  const values = new URLSearchParams(query);
  const text = (name: string): string | undefined => values.get(name) ?? undefined;
  return {
    scenario: values.get('scenario') ?? DEFAULT_SCENARIO,
    opened: given(text('flight'), isOpened, false),
    seed: seed(text('seed')),
    forceWebGl2: values.get('graphics') === 'webgl2',
    weather: {
      hour: hourOf(values.get('light') ?? DEFAULT_LIGHT),
      fog: fogCalled(values.get('fog') ?? 'none'),
      clouds: cloudsCalled(values.get('clouds') ?? 'few'),
    },
    pauseAtS: given(text('at'), seconds, undefined),
    shutterS: given(text('shutter'), shutter, undefined),
    readoutS: given(text('readout'), readout, 0),
    aperture: given(text('aperture'), aperture, undefined),
    focusM: given(text('focus'), focus, undefined),
    camera: cameraCalled(values.get('camera') ?? DEFAULT_CAMERA),
    mounted: {
      tiltDeg: given(text('tilt'), tilt, DEFAULT_TILT_DEG),
      lens: lens(values.get('lens') ?? 'ordinary'),
    },
    instruments: isOn('instruments', values.get('instruments') ?? 'on'),
    overlays: overlaysCalled(values.get('overlays')),
    tier: given(text('quality'), tierCalled, undefined),
    isWhole: given(text('points'), isWhole, false),
    left: effectsCalled(values.get('without')),
    timing: isOn('timing', values.get('timing') ?? 'off'),
    size: given(text('size'), pictureSize, undefined),
  };
}
