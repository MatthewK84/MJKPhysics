/** What the telemetry panel plots, and which color means what (#40). */
import type { RangeLimits } from './range.ts';

/** The colors in tokens.css, `--line-<name>`: one for each axis, each rotor, and the vehicle. */
export type LineColor = 'roll' | 'pitch' | 'yaw' | `rotor-${string}` | 'vehicle';

export interface Line {
  readonly name: string;
  readonly color: LineColor;
  /** The names of the engine's fields: what is, and what the controller asks for. */
  readonly field: string;
  readonly setpoint?: string;
}

export interface Signal extends RangeLimits {
  readonly title: string;
  readonly unit: string;
  /** The unit shown, for one of the engine's. */
  readonly scale: number;
  readonly digits: number;
  readonly wraps: boolean;
  readonly lines: readonly Line[];
  /** Said in place of lines that this vehicle does not have. */
  readonly absent: string;
}

const DEGREES = 180 / Math.PI;
const REVOLUTIONS_PER_MINUTE = 60 / (2 * Math.PI);
const AXES = ['roll', 'pitch', 'yaw'] as const;

/** A line for each rotor, called as `names` has it, of the field `<field>_<index>`. */
function rotorLines(field: string, names: readonly string[]): readonly Line[] {
  return names.map((name, index) => ({
    name,
    color: `rotor-${String(index)}`,
    field: `${field}_${String(index)}`,
  }));
}

const ATTITUDE: Signal = {
  title: 'Attitude',
  unit: '°',
  scale: DEGREES,
  digits: 1,
  leastSpan: 6,
  positive: false,
  wraps: true,
  lines: AXES.map((axis) => ({
    name: axis,
    color: axis,
    field: axis,
    setpoint: `${axis}_setpoint`,
  })),
  absent: 'No attitude yet',
};

const RATES: Signal = {
  title: 'Rates',
  unit: '°/s',
  scale: DEGREES,
  digits: 0,
  leastSpan: 30,
  positive: false,
  wraps: false,
  lines: AXES.map((axis) => ({
    name: axis,
    color: axis,
    field: `${axis}_rate`,
    setpoint: `${axis}_rate_setpoint`,
  })),
  absent: 'No rates yet',
};

const HEIGHT: Signal = {
  title: 'Height',
  unit: 'm',
  scale: -1,
  digits: 2,
  leastSpan: 1,
  positive: false,
  wraps: false,
  lines: [{ name: 'height', color: 'vehicle', field: 'down' }],
  absent: 'No height yet',
};

/** The six plots, from the top, for a vehicle whose rotors are called `rotors`. */
export function signalsOf(rotors: readonly string[]): readonly Signal[] {
  const each = { positive: true, wraps: false } as const;
  return [
    ATTITUDE,
    RATES,
    {
      ...each,
      title: 'Motor speed',
      unit: 'rpm',
      scale: REVOLUTIONS_PER_MINUTE,
      digits: 0,
      leastSpan: 200,
      lines: rotorLines('rotor_speed', rotors),
      absent: 'No motor speeds yet',
    },
    {
      ...each,
      title: 'Thrust',
      unit: 'N',
      scale: 1,
      digits: 2,
      leastSpan: 0.02,
      lines: rotorLines('rotor_thrust', rotors),
      absent: 'No thrust yet',
    },
    {
      ...each,
      title: 'Motor current',
      unit: 'A',
      scale: 1,
      digits: 2,
      leastSpan: 0.02,
      lines: rotorLines('rotor_current', rotors),
      absent: "This vehicle's motor model has no current",
    },
    HEIGHT,
  ];
}
