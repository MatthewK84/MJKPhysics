/** Gamepads and radios for the browser tests: what the page's Gamepad API is made to show. */
import type { Page } from '@playwright/test';

/** What a simulated device reports. */
export interface SimulatedPad {
  readonly id: string;
  readonly mapping: string;
  readonly axes: readonly number[];
  /** The numbers of the buttons that are pressed. */
  readonly pressed: readonly number[];
}

const BUTTONS = 12;

/** Eight channels, as EdgeTX sends them; the fifth is a switch in its low position. */
export const RADIO: SimulatedPad = {
  id: 'EdgeTX Test radio Joystick (Vendor: 1209 Product: 4f54)',
  mapping: '',
  axes: [0, 0, 0, 0, -1, 0, 0, 0],
  pressed: [],
};

/** Has the page's Gamepad API show what `move` last sent, before any script runs. */
export async function simulateDevices(page: Page): Promise<void> {
  await page.addInitScript(() => {
    let shown: readonly object[] = [];
    Object.defineProperty(navigator, 'getGamepads', { value: () => shown });
    addEventListener('simulated-pads', (event) => {
      if (event instanceof CustomEvent && Array.isArray(event.detail)) {
        shown = event.detail;
      }
    });
  });
}

/** Moves the simulated device to `pad`, or takes it away. */
export async function move(page: Page, pad: SimulatedPad | undefined): Promise<void> {
  const shown = (pad === undefined ? [] : [pad]).map(({ pressed, ...rest }) => ({
    ...rest,
    index: 0,
    connected: true,
    buttons: Array.from({ length: BUTTONS }, (_, index) => ({ pressed: pressed.includes(index) })),
  }));
  await page.evaluate((detail) => {
    dispatchEvent(new CustomEvent('simulated-pads', { detail }));
  }, shown);
}

/** Moves the device to `pad`, and has the browser say that it is there. */
export async function connect(page: Page, pad: SimulatedPad): Promise<void> {
  await move(page, pad);
  await page.evaluate(() => {
    dispatchEvent(new Event('gamepadconnected'));
  });
}
