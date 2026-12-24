/** The pilot's input: the keyboard or a device, its settings, and what it asks the engine for. */
import type { PilotCommand, PilotMode } from '../engine.ts';
import { isFilledIn } from '../page.ts';
import { nameOf, stateOf, usualSettings } from './device.ts';
import type { DeviceState, Pad } from './device.ts';
import { KEYBOARD_SETTINGS, KeyboardSticks, MODE_KEY, isStickKey } from './keyboard.ts';
import { HOLD, TAKING_OVER, commandFor, readMode, readSticks } from './pilot.ts';
import type { ModeState } from './pilot.ts';
import { loadSettings, saveSettings } from './settings.ts';
import type { PilotSettings, Shelf } from './settings.ts';
import { nextMode } from './sticks.ts';
import type { Sticks } from './sticks.ts';

/** The keyboard's name in the menu of inputs and among the kept settings. */
export const KEYBOARD = 'keyboard';

/** An input to choose: the keyboard, or a device by its number. */
export interface InputChoice {
  readonly value: string;
  readonly name: string;
}

/** What the pilot's input says at one moment. */
export interface Reading {
  /** What the device reports; absent while it is not connected. */
  readonly device: DeviceState | undefined;
  readonly sticks: Sticks;
  readonly mode: PilotMode;
  readonly command: PilotCommand;
}

const NOTHING: DeviceState = { axes: [], buttons: [] };

/** The devices that the browser shows this page. It shows one after a button on it is pressed. */
function pads(): readonly Pad[] {
  return navigator
    .getGamepads()
    .filter((pad) => pad !== null)
    .filter(({ connected }) => connected);
}

/** The browser's storage. Reading it can fail, so nothing asks for it before it is needed. */
const SHELF: Shelf = {
  getItem: (key) => localStorage.getItem(key),
  setItem: (key, text) => {
    localStorage.setItem(key, text);
  },
};

/** Reads the chosen input. Listens to the keys all the time, and leaves them to the page unless `flying`. */
export class Controls {
  readonly #held = new Set<string>();
  readonly #keyboard = new KeyboardSticks();
  readonly #letters: () => boolean;
  #choice = KEYBOARD;
  /** The chosen device's id, by which it is known again when it comes back. */
  #id = KEYBOARD;
  #settings: PilotSettings;
  #mode: ModeState = TAKING_OVER;
  #flying = false;
  #readMs: number | undefined;

  /** `letters` tells whether the letter keys move the sticks now, or the camera. */
  constructor(letters: () => boolean) {
    this.#letters = letters;
    this.#settings = loadSettings(SHELF, KEYBOARD, KEYBOARD_SETTINGS);
    this.#listenToKeys();
  }

  get choice(): string {
    return this.#choice;
  }

  get settings(): PilotSettings {
    return this.#settings;
  }

  /** The settings that the chosen input has before anyone changes them. */
  get usual(): PilotSettings {
    const pad = this.#pad();
    return pad === undefined ? KEYBOARD_SETTINGS : usualSettings(pad);
  }

  /** Every input there is now. */
  choices(): readonly InputChoice[] {
    const devices = pads().map((pad) => ({ value: String(pad.index), name: nameOf(pad) }));
    return [{ value: KEYBOARD, name: 'Keyboard' }, ...devices];
  }

  /** Reads the input called `value` from now on. */
  choose(value: string): void {
    this.#choice = value;
    const pad = this.#pad();
    this.#id = pad?.id ?? KEYBOARD;
    this.#settings = loadSettings(SHELF, this.#id, this.usual);
    this.#mode = { ...this.#mode, pressed: true, position: undefined };
  }

  /** Uses `settings` for the chosen input, and keeps them. Returns whether the browser did. */
  change(settings: PilotSettings): boolean {
    this.#settings = settings;
    return saveSettings(SHELF, this.#id, settings);
  }

  /** The pilot takes over, holding the place, or lets go. */
  fly(flying: boolean): void {
    this.#flying = flying;
    this.#mode = TAKING_OVER;
  }

  /** What the input says at `nowMs`. If the device is gone, the vehicle is to hold its place. */
  read(nowMs: number): Reading {
    const device = this.#device(nowMs);
    const sticks = readSticks(this.#settings, device ?? NOTHING);
    if (device === undefined) {
      this.#mode = { ...this.#mode, mode: HOLD.mode, position: undefined };
      return { device, sticks, mode: HOLD.mode, command: HOLD };
    }
    this.#mode = readMode(this.#mode, this.#settings, device);
    const { mode } = this.#mode;
    return { device, sticks, mode, command: commandFor(mode, sticks, this.#settings) };
  }

  #device(nowMs: number): DeviceState | undefined {
    const dtS = (nowMs - (this.#readMs ?? nowMs)) / 1000;
    this.#readMs = nowMs;
    if (this.#choice !== KEYBOARD) {
      const pad = this.#pad();
      return pad === undefined ? undefined : stateOf(pad);
    }
    const codes = [...this.#held].filter((code) => this.#letters() || !code.startsWith('Key'));
    return this.#keyboard.step(new Set(codes), dtS);
  }

  /** The chosen device, under whatever number it has now. */
  #pad(): Pad | undefined {
    if (this.#choice === KEYBOARD) {
      return undefined;
    }
    const all = pads();
    const chosen = all.find(({ index }) => String(index) === this.#choice);
    return this.#id === KEYBOARD || chosen?.id === this.#id
      ? chosen
      : all.find(({ id }) => id === this.#id);
  }

  #listenToKeys(): void {
    addEventListener('keydown', (event) => {
      const { code } = event;
      if (isFilledIn(event) || event.ctrlKey || event.metaKey || event.altKey) {
        return;
      }
      if (isStickKey(code)) {
        this.#held.add(code);
        // An arrow would scroll a panel as well.
        this.#keep(event);
      } else if (code === MODE_KEY && this.#flying && !event.repeat) {
        this.#mode = { ...this.#mode, mode: nextMode(this.#mode.mode) };
      }
    });
    addEventListener('keyup', ({ code }) => {
      this.#held.delete(code);
    });
    // A key let go while another window has the keyboard is never reported.
    addEventListener('blur', () => {
      this.#held.clear();
    });
  }

  #keep(event: Event): void {
    if (this.#flying) {
      event.preventDefault();
    }
  }
}
