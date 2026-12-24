/** One stick's row in the setup panel: where it is now, its axis, and how it answers. */
import { withStick } from './settings.ts';
import type { PilotSettings } from './settings.ts';
import type { StickName } from './sticks.ts';

/** The largest values of the row's fields. */
export interface RowLimits {
  readonly deadband: number;
  readonly rateDegS: number;
}

const LABELS: Readonly<Record<StickName, string>> = {
  roll: 'Roll',
  pitch: 'Pitch',
  yaw: 'Yaw',
  throttle: 'Throttle',
};

/** A field for a whole number from 0 to `most`. */
function numberField(label: string, most: number): HTMLInputElement {
  const field = document.createElement('input');
  field.type = 'number';
  field.min = '0';
  field.max = String(most);
  field.required = true;
  field.setAttribute('aria-label', label);
  return field;
}

function reverseField(label: string): HTMLInputElement {
  const field = document.createElement('input');
  field.type = 'checkbox';
  field.setAttribute('aria-label', label);
  return field;
}

function cellWith(child: HTMLElement): HTMLTableCellElement {
  const cell = document.createElement('td');
  cell.append(child);
  return cell;
}

/** The field's number if it may be used, or `usual`. */
function numberIn(field: HTMLInputElement, usual: number): number {
  return field.validity.valid ? field.valueAsNumber : usual;
}

function percent(share: number): string {
  return String(Math.round(share * 100));
}

export class StickRow {
  readonly name: StickName;
  readonly #live = document.createElement('div');
  readonly #axis = document.createElement('select');
  readonly #reversed: HTMLInputElement;
  readonly #deadband: HTMLInputElement;
  readonly #expo: HTMLInputElement;
  /** None for the throttle, which acro does not turn into a rate. */
  readonly #rate: HTMLInputElement | undefined;

  /** Adds the row of the stick called `name` to `table`. */
  constructor(name: StickName, table: HTMLElement, { deadband, rateDegS }: RowLimits) {
    const label = LABELS[name];
    this.name = name;
    this.#live.className = 'live';
    this.#axis.setAttribute('aria-label', `${label} axis`);
    this.#reversed = reverseField(`${label} reversed`);
    this.#deadband = numberField(`${label} deadband, percent`, deadband * 100);
    this.#expo = numberField(`${label} expo, percent`, 100);
    this.#rate =
      name === 'throttle'
        ? undefined
        : numberField(`${label} rate in acro, degrees a second`, rateDegS);
    const heading = document.createElement('th');
    heading.scope = 'row';
    heading.append(label);
    const row = document.createElement('tr');
    const fields = [this.#live, ...this.#fields()];
    row.append(heading, ...fields.map(cellWith));
    table.append(row);
  }

  /** Calls `action` after a field has changed. */
  onChange(action: () => void): void {
    for (const field of this.#fields()) {
      field.addEventListener('change', action);
    }
  }

  /** Shows the settings of this stick, on a device with `axes` axes. The keyboard has none. */
  fill(settings: PilotSettings, axes: number, keyboard: boolean): void {
    const { axis, reversed, deadband, expo } = settings.sticks[this.name];
    const numbers = Array.from({ length: Math.max(axes, axis + 1) }, (_, index) => index);
    this.#axis.replaceChildren(
      ...numbers.map((index) => new Option(String(index + 1), String(index))),
    );
    this.#axis.value = String(axis);
    this.#reversed.checked = reversed;
    this.#deadband.value = percent(deadband);
    this.#expo.value = percent(expo);
    for (const field of [this.#axis, this.#reversed, this.#deadband]) {
      field.disabled = keyboard;
    }
    if (this.#rate !== undefined && this.name !== 'throttle') {
      this.#rate.value = String(settings.ratesDegS[this.name]);
    }
  }

  /** `settings` with what the fields say. A field that makes no sense changes nothing. */
  changed(settings: PilotSettings): PilotSettings {
    const { name } = this;
    const { deadband, expo } = settings.sticks[name];
    const result = withStick(settings, name, {
      axis: Number(this.#axis.value),
      reversed: this.#reversed.checked,
      deadband: numberIn(this.#deadband, deadband * 100) / 100,
      expo: numberIn(this.#expo, expo * 100) / 100,
    });
    if (this.#rate === undefined || name === 'throttle') {
      return result;
    }
    const rate = numberIn(this.#rate, settings.ratesDegS[name]);
    return { ...result, ratesDegS: { ...settings.ratesDegS, [name]: rate } };
  }

  /** Shows where the stick is, from −1 to 1, after calibration, deadband and expo. */
  showStick(value: number): void {
    this.#live.style.setProperty('--at', value.toFixed(3));
    this.#live.title = `${(value * 100).toFixed(0)}%`;
  }

  #fields(): readonly (HTMLInputElement | HTMLSelectElement)[] {
    const usual = [this.#axis, this.#reversed, this.#deadband, this.#expo];
    return this.#rate === undefined ? usual : [...usual, this.#rate];
  }
}
