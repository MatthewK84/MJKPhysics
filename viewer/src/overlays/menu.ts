/** The list of overlays: what is drawn, in which color, how much of it, and at which scale (#41). */
import { hasWings, rotorsOf } from '../airframe/shape.ts';
import type { AirframeShape } from '../airframe/shape.ts';
import { button, element, write } from '../page.ts';
import { reading } from '../plots/plot.ts';
import { rotorNames } from '../plots/rotor-names.ts';
import { columnsOf, vectorAt } from './columns.ts';
import type { Columns, Triple } from './columns.ts';
import { OVERLAYS } from './names.ts';
import type { OverlayName } from './names.ts';
import { scalesOf } from './scales.ts';

/** Numbers that change faster than this can't be read. */
const REWRITE_MS = 100;
const DEGREES = 180 / Math.PI;

/** The number that a key shows, from a row. */
type Read = (row: Float64Array) => number;

/** One color of an entry. */
interface Key {
  readonly name: string;
  /** The design token of its color, without the dashes; none for a symbol. */
  readonly color?: string;
  readonly dashed?: boolean;
  /** The number that is written, and with how many decimals. */
  readonly read?: Read;
  readonly digits?: number;
}

/** What an entry says beside its name. */
interface Entry {
  readonly keys: readonly Key[];
  /** The unit, and what 1 m stands for. */
  readonly scale: string;
}

interface Readout {
  readonly place: HTMLElement;
  readonly read: Read;
  readonly digits: number;
}

/** What 1 m stands for, such as `20 N`. */
function scaled(value: number, unit: string): string {
  return `${String(Number(value.toPrecision(1)))} ${unit}`;
}

/** The length of the vector at `places`. */
function lengthAt(places: Triple): Read {
  return (row) => Math.hypot(...vectorAt(row, places));
}

/** Each rotor with its thrust. */
function thrustKeys(shape: AirframeShape, { rotors }: Columns): readonly Key[] {
  return rotorNames(rotorsOf(shape)).map((name, index) => ({
    name,
    color: `line-rotor-${String(index)}`,
    ...(rotors[index] === undefined ? {} : { read: lengthAt(rotors[index]), digits: 2 }),
  }));
}

/** Each control surface with its angle in degrees. */
function surfaceKeys({ surfaces: drawn }: AirframeShape, { surfaces }: Columns): readonly Key[] {
  return drawn.map(({ name, index }) => {
    const read = (row: Float64Array): number =>
      (row[surfaces[index] ?? -1] ?? Number.NaN) * DEGREES;
    return { name, color: 'overlay-surface', read, digits: 1 };
  });
}

function entriesFor(shape: AirframeShape, columns: Columns): Record<OverlayName, Entry> {
  const scales = scalesOf(shape);
  const axes = ['roll', 'pitch', 'yaw'];
  const single = (color: string, vector: Triple, digits: number): readonly Key[] => [
    { name: '', color, read: lengthAt(vector), digits },
  ];
  return {
    body: {
      keys: ['x', 'y', 'z'].map((name, axis) => ({ name, color: `line-${axes[axis] ?? ''}` })),
      scale: '',
    },
    world: { keys: [{ name: 'N E D', color: 'overlay-world' }], scale: '' },
    thrust: { keys: thrustKeys(shape, columns), scale: scaled(scales.force, 'N') },
    drag: { keys: single('overlay-force', columns.drag, 3), scale: scaled(scales.drag, 'N') },
    force: { keys: single('overlay-force', columns.force, 2), scale: scaled(scales.force, 'N') },
    moment: {
      keys: single('overlay-moment', columns.moment, 4),
      scale: scaled(scales.moment, 'N·m'),
    },
    velocity: {
      keys: single('overlay-velocity', columns.velocity, 2),
      scale: scaled(scales.velocity, 'm/s'),
    },
    surfaces: { keys: surfaceKeys(shape, columns), scale: '' },
    centers: {
      keys: [{ name: 'CG' }, { name: shape.centerOfPressure === undefined ? 'CP –' : 'CP' }],
      scale: '',
    },
    trails: {
      keys: [
        { name: 'flown', color: 'overlay-trail' },
        { name: 'target', color: 'overlay-trail', dashed: true },
      ],
      scale: '',
    },
  };
}

export class Menu {
  readonly #switches: ReadonlyMap<OverlayName, HTMLButtonElement>;
  #readouts: readonly Readout[] = [];
  #writtenMs = -Infinity;

  /** Calls `change` with the overlay whose switch is pressed. */
  constructor(change: (name: OverlayName) => void) {
    const found = OVERLAYS.map((name) => [name, button(`overlay-${name}`)] as const);
    this.#switches = new Map(found);
    for (const [name, entry] of this.#switches) {
      entry.addEventListener('click', () => {
        change(name);
      });
    }
  }

  /** Lists what a vehicle of `shape` has, whose rows have these `fields`. */
  begin(shape: AirframeShape, fields: readonly string[]): void {
    element('overlay-surfaces-row').hidden = !hasWings(shape);
    const entries = entriesFor(shape, columnsOf(fields, rotorsOf(shape).length));
    this.#readouts = OVERLAYS.flatMap((name) => {
      const { keys, scale } = entries[name];
      write(element(`overlay-${name}-scale`), scale);
      const written = keys.map((key) => this.#key(key));
      element(`overlay-${name}-keys`).replaceChildren(...written.map(({ part }) => part));
      return written.flatMap(({ readout }) => readout ?? []);
    });
    this.#writtenMs = -Infinity;
  }

  /** Marks the overlays in `on` as shown. */
  mark(on: ReadonlySet<OverlayName>): void {
    for (const [name, entry] of this.#switches) {
      entry.setAttribute('aria-pressed', String(on.has(name)));
    }
  }

  /** Writes the values in `row`, in the picture at `nowMs`. */
  show(nowMs: number, row: Float64Array): void {
    if (nowMs - this.#writtenMs < REWRITE_MS) {
      return;
    }
    this.#writtenMs = nowMs;
    for (const { place, read, digits } of this.#readouts) {
      write(place, reading(read(row), digits));
    }
  }

  #key({ name, color, dashed, read, digits }: Key): { part: HTMLElement; readout?: Readout } {
    const part = document.createElement('span');
    part.className = 'key';
    if (color !== undefined) {
      const line = document.createElement('i');
      line.className = dashed === true ? 'line-key dashed' : 'line-key';
      line.style.setProperty('--line', `var(--${color})`);
      part.append(line);
    }
    part.append(name);
    if (read === undefined) {
      return { part };
    }
    const place = document.createElement('output');
    place.append('–');
    part.append(place);
    return { part, readout: { place, read, digits: digits ?? 0 } };
  }
}
