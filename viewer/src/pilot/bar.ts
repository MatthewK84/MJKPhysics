/** The bar under the strip: who flies, with what, and what to do with the flight afterward. */
import { button, element, menu, write } from '../page.ts';
import type { InputChoice } from './controls.ts';

/** Who flies now. */
export type Hands = 'nobody' | 'mission' | 'pilot' | 'recording';

/** What the note beside the buttons is about. */
export type Note = 'keyboard' | 'device' | 'lost' | 'route' | 'recorded';

const KEY_HINT = 'W S throttle, A D yaw, arrows pitch and roll, M next mode';

function sameChoices(listed: HTMLSelectElement, choices: readonly InputChoice[]): boolean {
  const now = Array.from(listed.options, ({ value, text }) => `${value} ${text}`);
  return now.join('\n') === choices.map(({ value, name }) => `${value} ${name}`).join('\n');
}

/** Shows what it is given, and passes on what is pressed. */
export class PilotBar {
  readonly #input = menu('input');
  /** In the bar, and among the instruments. */
  readonly #modes = [element('mode'), element('hud-mode')];
  readonly #note = element('note');
  readonly #touchdown = element('touchdown');
  readonly #take = button('take');
  readonly #end = button('end');
  readonly #replay = button('replay');
  readonly #save = button('save');

  /**
   * Shows who flies: which buttons there are, and the mode until a pilot's is known. A vehicle that no
   * pilot can fly, not `isSteerable`, has no button to take control.
   */
  show(hands: Hands, isSteerable: boolean): void {
    const names = { nobody: '–', mission: 'Mission', pilot: 'Position', recording: 'Replay' };
    this.#writeMode(names[hands]);
    this.#take.disabled = hands === 'nobody';
    this.#take.hidden = hands === 'pilot' || !isSteerable;
    this.#end.hidden = hands !== 'pilot';
  }

  /** The mode that the pilot flies in. */
  showMode(name: string): void {
    this.#writeMode(name);
  }

  /**
   * Says something about the input: its keys, that it is gone, that a recording has no more, or that
   * the vehicle takes none.
   */
  showNote(input: Note): void {
    const notes = {
      keyboard: KEY_HINT,
      device: '',
      lost: 'Input lost. The vehicle holds its place until the input is back.',
      route: 'This aircraft flies its route by itself. It cannot be flown by hand yet.',
      recorded: 'This is as far as it was flown. Take control to go on.',
    };
    write(this.#note, notes[input]);
    this.#note.classList.toggle('caution', input === 'lost');
  }

  /** Shows a piloted flight's landing speed, and whether there is a flight to replay and save. */
  showFlown(
    flown: { readonly log?: string; readonly touchdownMS: number | undefined } | undefined,
  ): void {
    this.#replay.hidden = flown === undefined;
    this.#save.hidden = flown?.log === undefined;
    const touchdownMS = flown?.touchdownMS;
    const text = touchdownMS === undefined ? '' : `Came down at ${touchdownMS.toFixed(1)} m/s`;
    write(this.#touchdown, text);
  }

  /** Lists the inputs there are, with `chosen` shown. One that is gone stays listed. */
  showInputs(choices: readonly InputChoice[], chosen: string): void {
    const gone = choices.every(({ value }) => value !== chosen);
    const all = gone ? [...choices, { value: chosen, name: 'Not connected' }] : choices;
    if (!sameChoices(this.#input, all)) {
      this.#input.replaceChildren(...all.map(({ value, name }) => new Option(name, value)));
    }
    this.#input.value = chosen;
    // A long name is cut off in the menu.
    this.#input.title = all.find(({ value }) => value === chosen)?.name ?? '';
  }

  onInput(action: (value: string) => void): void {
    this.#input.addEventListener('change', () => {
      action(this.#input.value);
    });
    this.#input.disabled = false;
  }

  onTake(action: () => void): void {
    this.#take.addEventListener('click', action);
  }

  onEnd(action: () => void): void {
    this.#end.addEventListener('click', action);
  }

  onReplay(action: () => void): void {
    this.#replay.addEventListener('click', action);
  }

  onSave(action: () => void): void {
    this.#save.addEventListener('click', action);
  }

  #writeMode(name: string): void {
    for (const place of this.#modes) {
      write(place, name);
    }
  }
}
