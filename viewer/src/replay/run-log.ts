/**
 * A saved flight (#70): the part of a run log that it takes to fly it again.
 *
 * `mjk run` and the page's button "Save flight" write run logs. They hold the scenario, the seed and the
 * pilot's commands or an autopilot's outputs, each with its tick, and the fingerprint that the flight ended
 * with. What else is in them is what came of it, which the engine finds again.
 */
import type { AutopilotOutputs, FlightInput } from '../engine.ts';
import type { TimedCommand } from '../physics/recording.ts';

/** The version of the logs that this page reads: `FORMAT_VERSION` in crates/mjk-sim/src/run_log.rs. */
const FORMAT_VERSION = 3;

/** What to fly again, and how it ended. */
export interface RecordedFlight {
  /** What the scenario calls itself. */
  readonly scenario: string;
  readonly scenarioText: string;
  readonly airframeText: string;
  /** The airframe its controllers were designed for, in a run of a batch that varied it. */
  readonly designText: string | undefined;
  /** The name of the terrain file it was flown over, if any. */
  readonly terrainFile: string | undefined;
  readonly seed: bigint;
  /** Its length, in milliseconds. */
  readonly ticks: number;
  /** In order. */
  readonly commands: readonly TimedCommand[];
  /** The fingerprint it ended with. */
  readonly fingerprint: string;
}

/** Something in the file is not as run logs have it. */
function wrong(what: string): Error {
  return new Error(`This is not a run log that this page can fly: ${what}.`);
}

type Fields = Readonly<Record<string, unknown>>;

function isFields(value: unknown): value is Fields {
  return typeof value === 'object' && value !== null && !Array.isArray(value);
}

/** The object `value`, called `name` in errors. */
function fieldsOf(value: unknown, name: string): Fields {
  if (!isFields(value)) {
    throw wrong(`it has no ${name}`);
  }
  return value;
}

function textOf(fields: Fields, name: string): string {
  const value = fields[name];
  if (typeof value !== 'string') {
    throw wrong(`its ${name} is not a text`);
  }
  return value;
}

function numberOf(value: unknown, name: string): number {
  if (typeof value !== 'number' || !Number.isFinite(value)) {
    throw wrong(`its ${name} is not a number`);
  }
  return value;
}

function tickOf(value: unknown, name: string): number {
  const tick = numberOf(value, name);
  if (!Number.isSafeInteger(tick) || tick < 0) {
    throw wrong(`its ${name} is not a whole number from 0`);
  }
  return tick;
}

/** The seed, which can have more digits than a number in JavaScript: so it is read from the text itself. */
function seedIn(text: string): bigint {
  // In the scenario's own text, which comes with the log, a backslash stands before each quotation mark.
  const digits = /"seed"\s*:\s*(\d{1,20})\s*[,}]/.exec(text)?.[1];
  if (digits === undefined) {
    throw wrong('it has no seed');
  }
  return BigInt(digits);
}

function outputsOf(given: Fields): AutopilotOutputs {
  const listed = (value: unknown, name: string): readonly number[] => {
    if (!Array.isArray(value)) {
      throw wrong(`it has no ${name}s`);
    }
    return (value as readonly unknown[]).map((own) => numberOf(own, name));
  };
  return {
    mode: 'autopilot',
    motors: listed(given['motors'], 'motor'),
    // Left out where none is to move.
    surfaces: listed(given['surfaces'] ?? [], 'surface'),
  };
}

function commandOf(value: unknown): FlightInput {
  const [entry] = Object.entries(fieldsOf(value, 'command'));
  const [mode, given] = entry ?? [];
  const sticks = fieldsOf(given, 'sticks');
  const stick = (name: string): number => numberOf(sticks[name], name);
  if (mode === 'autopilot') {
    return outputsOf(sticks);
  }
  if (mode === 'acro') {
    const rates: unknown = sticks['rates_rad_s'];
    const [roll, pitch, yaw] = Array.isArray(rates) ? (rates as readonly unknown[]) : [];
    return {
      mode,
      roll: numberOf(roll, 'roll rate'),
      pitch: numberOf(pitch, 'pitch rate'),
      yaw: numberOf(yaw, 'yaw rate'),
      throttle: stick('throttle'),
    };
  }
  if (mode !== 'angle' && mode !== 'altitude' && mode !== 'position') {
    throw wrong(`a pilot does not fly "${mode ?? ''}"`);
  }
  return {
    mode,
    roll: stick('roll'),
    pitch: stick('pitch'),
    yaw: stick('yaw'),
    throttle: stick('throttle'),
  };
}

function commandsOf(value: unknown): readonly TimedCommand[] {
  if (!Array.isArray(value)) {
    throw wrong('it has no inputs');
  }
  return (value as readonly unknown[]).map((entry) => {
    const input = fieldsOf(entry, 'input');
    return { tick: tickOf(input['tick'], 'tick'), command: commandOf(input['command']) };
  });
}

function parsed(text: string): Fields {
  try {
    return fieldsOf(JSON.parse(text), 'fields');
  } catch (error) {
    throw error instanceof SyntaxError ? wrong('it is not JSON') : error;
  }
}

/** Reads a run log. Throws if it is none, or one of the engine's own reference scenario. */
export function readRunLog(text: string): RecordedFlight {
  const log = parsed(text);
  if (log['format_version'] !== FORMAT_VERSION) {
    throw wrong(`its format_version is not ${String(FORMAT_VERSION)}`);
  }
  if (log['source'] === undefined) {
    throw wrong('it is of the reference scenario, which has no airframe to draw');
  }
  const source = fieldsOf(log['source'], 'source');
  const { terrain, design_text: design } = source;
  return {
    scenario: textOf(log, 'scenario'),
    scenarioText: textOf(source, 'scenario_text'),
    airframeText: textOf(source, 'airframe_text'),
    designText: design === undefined ? undefined : textOf(source, 'design_text'),
    terrainFile: terrain === undefined ? undefined : textOf(fieldsOf(terrain, 'terrain'), 'file'),
    seed: seedIn(text),
    ticks: tickOf(log['ticks'], 'length'),
    commands: commandsOf(log['inputs']),
    fingerprint: textOf(log, 'final_hash'),
  };
}

/** The same log with nothing in it but what `readRunLog` reads: a hundredth of its length or less. */
export function shortened(text: string): string {
  const log = parsed(text);
  const kept = {
    format_version: log['format_version'],
    scenario: log['scenario'],
    ticks: log['ticks'],
    source: log['source'],
    inputs: log['inputs'],
    final_hash: log['final_hash'],
  };
  return `{"seed":${String(seedIn(text))},${JSON.stringify(kept).slice(1)}`;
}
