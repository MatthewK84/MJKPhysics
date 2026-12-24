/** The setup panel: how the chosen input's axes and buttons become sticks and modes. */
import { button, element, menu, write } from '../page.ts';
import { Calibration } from './calibration.ts';
import { KEYBOARD } from './controls.ts';
import type { Controls, Reading } from './controls.ts';
import type { DeviceState } from './device.ts';
import { DEFAULT_SWITCH, MOST_DEADBAND, MOST_RATE_DEG_S } from './settings.ts';
import type { ModeInput, PilotSettings, SwitchModes } from './settings.ts';
import { StickRow } from './stick-row.ts';
import { MODES, MODE_NAMES, STICKS, modeCalled } from './sticks.ts';

const SWITCH_MENUS = ['switch-low', 'switch-middle', 'switch-high'] as const;

/** A mode input as the value of a menu's entry. */
function valueOf(input: ModeInput): string {
  return input.kind === 'none' ? 'none' : `${input.kind} ${String(input.index)}`;
}

/** The entries of the menu of mode inputs, for a device with these axes and buttons. */
function modeInputs({ axes, buttons }: DeviceState): readonly Option[] {
  return [
    { value: 'none', text: 'Only the key M' },
    ...buttons.map((_, index) => ({
      value: `button ${String(index)}`,
      text: `Button ${String(index + 1)}: next mode`,
    })),
    ...axes.map((_, index) => ({
      value: `switch ${String(index)}`,
      text: `Axis ${String(index + 1)} as a switch`,
    })),
  ];
}

interface Option {
  readonly value: string;
  readonly text: string;
}

/** The numbers, counted from 1 as the menus do, of the buttons that are pressed. */
function pressedNow({ buttons }: DeviceState): string {
  const pressed = buttons.flatMap((down, index) => (down ? [String(index + 1)] : []));
  return pressed.length === 0 ? 'none' : pressed.join(', ');
}

/** Shows and changes the settings of one input at a time. */
export class SetupPanel {
  readonly #controls: Controls;
  readonly #panel = element('panel');
  readonly #open = button('setup');
  readonly #rows: readonly StickRow[];
  readonly #modeInput = menu('mode-input');
  readonly #switch = SWITCH_MENUS.map((id) => menu(id));
  readonly #calibrate = button('calibrate');
  readonly #hint = element('calibrate-hint');
  #calibration: Calibration | undefined;
  /** The input, and how many axes and buttons it has, that the menus were filled for. */
  #filledFor = '';
  #device: DeviceState = { axes: [], buttons: [] };

  constructor(controls: Controls) {
    this.#controls = controls;
    const limits = { deadband: MOST_DEADBAND, rateDegS: MOST_RATE_DEG_S };
    this.#rows = STICKS.map((name) => new StickRow(name, element('sticks'), limits));
    for (const row of this.#rows) {
      row.onChange(() => {
        this.#keep(row.changed(this.#controls.settings));
      });
    }
    this.#switch.forEach((list) => {
      list.replaceChildren(...MODES.map((mode) => new Option(MODE_NAMES[mode], mode)));
    });
    this.#listen();
  }

  /** Shows `reading`, if the panel is open. */
  show({ device, sticks }: Reading): void {
    if (this.#panel.hidden || device === undefined) {
      return;
    }
    this.#device = device;
    this.#fill();
    this.#calibration?.watch(device.axes);
    for (const row of this.#rows) {
      row.showStick(sticks[row.name]);
    }
    write(element('pressed'), pressedNow(device));
  }

  /** Fills the menus and fields again, for example because another input was chosen. */
  refresh(): void {
    this.#filledFor = '';
    this.#stopCalibrating('');
  }

  #listen(): void {
    this.#open.addEventListener('click', () => {
      this.#panel.hidden = !this.#panel.hidden;
      this.#open.setAttribute('aria-expanded', String(!this.#panel.hidden));
      this.refresh();
    });
    this.#open.disabled = false;
    this.#modeInput.addEventListener('change', () => {
      this.#changeModeInput();
    });
    for (const list of this.#switch) {
      list.addEventListener('change', () => {
        this.#changeModeInput();
      });
    }
    this.#calibrate.addEventListener('click', () => {
      this.#goOnCalibrating();
    });
    button('defaults').addEventListener('click', () => {
      this.#keep(this.#controls.usual);
      this.refresh();
    });
  }

  #fill(): void {
    const { choice, settings } = this.#controls;
    const { axes, buttons } = this.#device;
    const filledFor = [choice, axes.length, buttons.length].join(' ');
    if (filledFor === this.#filledFor) {
      return;
    }
    this.#filledFor = filledFor;
    const keyboard = choice === KEYBOARD;
    for (const row of this.#rows) {
      row.fill(settings, axes.length, keyboard);
    }
    element('device-setup').hidden = keyboard;
    const entries = modeInputs(this.#device).map(({ text, value }) => new Option(text, value));
    this.#modeInput.replaceChildren(...entries);
    this.#modeInput.value = valueOf(settings.modeInput);
    this.#showSwitch(settings.modeInput);
  }

  #showSwitch(input: ModeInput): void {
    element('switch').hidden = input.kind !== 'switch';
    const modes = input.kind === 'switch' ? input.modes : DEFAULT_SWITCH;
    for (const [position, list] of this.#switch.entries()) {
      list.value = modes[position] ?? 'position';
    }
  }

  #changeModeInput(): void {
    const [kind, number] = this.#modeInput.value.split(' ');
    const index = Number(number);
    const [low, middle, high] = this.#switch.map(({ value }) => modeCalled(value) ?? 'position');
    const modes: SwitchModes = [low ?? 'angle', middle ?? 'altitude', high ?? 'position'];
    const inputs: Readonly<Record<string, ModeInput>> = {
      button: { kind: 'button', index },
      switch: { kind: 'switch', index, modes },
    };
    const modeInput = inputs[kind ?? ''] ?? { kind: 'none' };
    this.#keep({ ...this.#controls.settings, modeInput });
    this.#showSwitch(modeInput);
  }

  /** The button's two presses: the sticks are at rest, and they have been at all their ends. */
  #goOnCalibrating(): void {
    if (this.#calibration === undefined) {
      this.#calibration = new Calibration(this.#device.axes);
      write(this.#calibrate, 'Finish');
      write(this.#hint, 'Now move every stick to all its ends, then press Finish.');
      return;
    }
    try {
      this.#keep(this.#calibration.finish(this.#controls.settings));
      this.#stopCalibrating('Calibrated.');
    } catch (error) {
      this.#stopCalibrating(error instanceof Error ? error.message : String(error));
    }
  }

  #stopCalibrating(outcome: string): void {
    this.#calibration = undefined;
    write(this.#calibrate, 'Calibrate');
    const next = 'Leave every stick in its middle, the throttle too, then press Calibrate.';
    write(this.#hint, `${outcome} ${next}`.trim());
  }

  #keep(settings: PilotSettings): void {
    const kept = this.#controls.change(settings);
    write(element('kept'), kept ? '' : 'This browser does not keep settings for this page.');
  }
}
