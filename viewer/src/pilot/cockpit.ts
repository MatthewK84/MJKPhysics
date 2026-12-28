/** Who flies: hands the vehicle to a pilot, passes the sticks on, and keeps the flight they flew. */
import type { PilotCommand } from '../engine.ts';
import type { PilotedFlight } from '../physics/messages.ts';
import { PilotBar } from './bar.ts';
import type { Hands } from './bar.ts';
import { Controls, KEYBOARD } from './controls.ts';
import type { Reading } from './controls.ts';
import { jsonFile, offerDownload } from '../page.ts';
import { SetupPanel } from './panel.ts';
import { HOLD, sameCommand } from './pilot.ts';
import { MODE_NAMES } from './sticks.ts';

/** What the cockpit has the rest of the page do. */
export interface CockpitActions {
  readonly command: (command: PilotCommand) => void;
  readonly end: () => void;
  /** Fly the flight again from its start. */
  readonly replay: () => void;
  /** True if the letter keys move the camera now, and not the sticks. */
  readonly cameraHasLetters: () => boolean;
}

/** A piloted flight that is over, and its fingerprint. */
interface Flown extends Omit<PilotedFlight, 'log'> {
  readonly fingerprint: string;
  /** None for a flight that was opened from its file. */
  readonly log?: string;
}

export class Cockpit {
  readonly #actions: CockpitActions;
  readonly #scenario: string;
  readonly #bar = new PilotBar();
  readonly #controls: Controls;
  readonly #panel: SetupPanel;
  #hands: Hands = 'nobody';
  #isSteerable = true;
  #asked: PilotCommand | undefined;
  #flown: Flown | undefined;

  constructor(scenario: string, actions: CockpitActions) {
    this.#scenario = scenario;
    this.#actions = actions;
    this.#controls = new Controls(() => !actions.cameraHasLetters());
    this.#panel = new SetupPanel(this.#controls);
    this.#listenToBar();
    this.#listenToPage();
    this.#hand('nobody');
    // A device may have come before the page listened for one.
    this.#offerNewest();
  }

  /** The scenario's mission is under way. A pilot may take the vehicle if it `isSteerable`. */
  flying(isSteerable: boolean): void {
    this.#isSteerable = isSteerable;
    this.#hand('mission');
  }

  /** True while a pilot flies. */
  get isPiloted(): boolean {
    return this.#hands === 'pilot';
  }

  /** A saved flight flies again, and has to end with `fingerprint`. */
  opened(fingerprint: string): void {
    this.#flown = { fingerprint, touchdownMS: undefined };
    this.#hand('recording');
  }

  /** A new flight is about to load. */
  loading(): void {
    this.#flown = undefined;
    this.#hand('nobody');
  }

  /** The time was turned back or forth. What a pilot has flown is flown again from there. */
  sought(): void {
    const piloted = this.#hands === 'pilot' || this.#flown !== undefined;
    this.#hand(piloted || this.#hands === 'recording' ? 'recording' : 'mission');
  }

  /** A flight stands still where nothing more was flown, or it does not. */
  atFront(stands: boolean): void {
    if (this.#hands === 'recording') {
      this.#bar.showNote(stands ? 'recorded' : 'device');
    }
  }

  /**
   * The flight ended with `fingerprint`, flown by a pilot if it is `piloted`. Throws if it was a
   * replay and did not end as the recorded flight did.
   */
  ended(fingerprint: string, piloted: PilotedFlight | undefined): void {
    const replayed = this.#hands === 'recording';
    if (piloted !== undefined) {
      this.#flown = { ...piloted, fingerprint };
    }
    this.#hand('nobody');
    if (replayed && this.#flown?.fingerprint !== fingerprint) {
      throw new Error('The replay did not end as the recorded flight did.');
    }
  }

  /** The flight could not start or go on. */
  failed(): void {
    this.#hand('nobody');
  }

  /** Reads the input, once for each picture, and asks the engine for what has changed. */
  frame(nowMs: number): void {
    const reading = this.#controls.read(nowMs);
    this.#panel.show(reading);
    if (this.#hands === 'pilot') {
      this.#bar.showMode(MODE_NAMES[reading.mode]);
      this.#showNote(reading);
      this.#ask(reading.command);
    }
  }

  #hand(hands: Hands): void {
    this.#hands = hands;
    this.#asked = undefined;
    this.#controls.fly(hands === 'pilot');
    this.#bar.show(hands, this.#isSteerable);
    this.#bar.showFlown(this.#flown);
    this.#bar.showNote(this.#isSteerable ? 'device' : 'route');
  }

  #ask(command: PilotCommand): void {
    if (this.#asked === undefined || !sameCommand(this.#asked, command)) {
      this.#asked = command;
      this.#actions.command(command);
    }
  }

  #showNote({ device }: Reading): void {
    const connected = this.#controls.choice === KEYBOARD ? 'keyboard' : 'device';
    this.#bar.showNote(device === undefined ? 'lost' : connected);
  }

  #listInputs(): void {
    this.#bar.showInputs(this.#controls.choices(), this.#controls.choice);
  }

  /** Lists the inputs, and takes the newest one in place of the keyboard unless a pilot flies. */
  #offerNewest(): void {
    const newest = this.#controls.choices().at(-1);
    const free = this.#controls.choice === KEYBOARD && this.#hands !== 'pilot';
    if (free && newest !== undefined) {
      this.#choose(newest.value);
    }
    this.#listInputs();
  }

  #choose(input: string): void {
    this.#controls.choose(input);
    this.#panel.refresh();
    this.#listInputs();
  }

  #listenToBar(): void {
    this.#bar.onInput((input) => {
      this.#choose(input);
    });
    this.#bar.onTake(() => {
      // What was flown from here on, before the time was turned back, is dropped.
      this.#flown = undefined;
      this.#hand('pilot');
      // The keys belong to the flight now, and not to a menu that was used before.
      if (document.activeElement instanceof HTMLElement) {
        document.activeElement.blur();
      }
    });
    this.#bar.onEnd(this.#actions.end);
    this.#bar.onReplay(this.#actions.replay);
    this.#bar.onSave(() => {
      if (this.#flown?.log !== undefined) {
        offerDownload(`${this.#scenario}-flight.json`, jsonFile(this.#flown.log));
      }
    });
  }

  #listenToPage(): void {
    addEventListener('gamepadconnected', () => {
      this.#offerNewest();
    });
    addEventListener('gamepaddisconnected', () => {
      this.#listInputs();
    });
    // A page that is not shown draws no pictures, so nothing reads the sticks.
    document.addEventListener('visibilitychange', () => {
      if (document.hidden && this.#hands === 'pilot') {
        this.#ask(HOLD);
      }
    });
  }
}
