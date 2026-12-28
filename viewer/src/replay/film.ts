/** The list behind the button "Film" (#70): opens a saved flight, and lays the camera's path through a flight. */
import {
  button,
  element,
  field,
  isWrittenIn,
  jsonFile,
  menu,
  offerDownload,
  write,
} from '../page.ts';
import { ANCHORS, NO_PATH, withKey, withoutKey } from './camera-path.ts';
import type { CameraPath, PathKey } from './camera-path.ts';
import type { Format, PictureSize } from './encoder.ts';
import type { Order } from './export.ts';
import { keepPath, keptPath } from './kept.ts';
import { pathText, readPath } from './path-file.ts';

/** What the list has the rest of the page do. */
export interface FilmActions {
  /** Fly the run log `text`. Throws if it is none. */
  readonly open: (text: string) => void;
  /** What is on the screen now, as a key; none before the flight. */
  readonly view: () => PathKey | undefined;
  /** Have the camera follow this path from now on. */
  readonly lay: (path: CameraPath) => void;
  /** Go to this moment of the flight. */
  readonly seek: (timeS: number) => void;
  /** Film the flight. */
  readonly film: (format: Format, order: Omit<Order, 'format'>) => Promise<Blob>;
}

/** What is wrong, in words. */
function reasonOf(error: unknown): string {
  return error instanceof Error ? error.message : String(error);
}

export class Film {
  readonly #actions: FilmActions;
  readonly #scenario: string;
  readonly #anchor = menu('anchor');
  readonly #keys = element('path-keys');
  readonly #note = element('film-note');
  readonly #save = button('path-save');
  readonly #clear = button('path-clear');
  readonly #size = menu('film-size');
  readonly #rate = menu('film-rate');
  readonly #export = button('film-export');
  readonly #progress = element('film-progress');
  #path: CameraPath = NO_PATH;
  /** Stops the film that is being made. */
  #filming: AbortController | undefined;

  /** `size` is offered for videos before the others, if the address asks for one. */
  constructor(scenario: string, actions: FilmActions, size: PictureSize | undefined) {
    this.#scenario = scenario;
    this.#actions = actions;
    if (size !== undefined) {
      const [width, height] = [size.width, size.height].map(String);
      const own = new Option(`${width ?? ''} × ${height ?? ''}`, `${width ?? ''}x${height ?? ''}`);
      this.#size.prepend(own);
      this.#size.value = own.value;
    }
  }

  /** Starts to listen. The path that was laid through this scenario in this tab is there again. */
  begin(): void {
    this.#listen();
    this.#opens('flight-open', 'flight-file', this.#actions.open);
    this.#opens('path-open', 'path-file', (text) => {
      this.#lay(readPath(text));
    });
    this.#offerVideo();
    const kept = keptPath(this.#scenario);
    this.#lay(kept === undefined ? NO_PATH : readPath(kept));
  }

  /** The button starts a film, and stops it. */
  #offerVideo(): void {
    for (const choice of [this.#size, this.#rate]) {
      choice.disabled = false;
    }
    this.#export.addEventListener('click', () => {
      if (this.#filming !== undefined) {
        this.#filming.abort(new Error('Stopped. There is no video.'));
        return;
      }
      this.#shoot().catch((error: unknown) => {
        write(this.#progress, reasonOf(error));
      });
    });
    this.#export.disabled = false;
    // What the keys change would show in the film.
    addEventListener(
      'keydown',
      (event) => {
        if (this.#filming !== undefined) {
          event.stopImmediatePropagation();
        }
      },
      { capture: true },
    );
  }

  /** Films the flight and offers the file. */
  async #shoot(): Promise<void> {
    const [width = 0, height = 0] = this.#size.value.split('x').map(Number);
    const format = { width, height, framesPerSecond: Number(this.#rate.value) };
    this.#filming = new AbortController();
    const { signal } = this.#filming;
    this.#hold(true);
    write(this.#progress, 'Flying to the end');
    try {
      const film = await this.#actions.film(format, {
        signal,
        progress: (taken, total): void => {
          write(this.#progress, `Picture ${String(taken)} of ${String(total)}`);
        },
      });
      const size = (film.size / 1e6).toFixed(1);
      write(this.#progress, `${this.#scenario}.webm, ${size} MB`);
      offerDownload(`${this.#scenario}.webm`, film);
    } finally {
      this.#filming = undefined;
      this.#hold(false);
    }
  }

  /** Keeps the rest of the page from changing the film, or no longer. */
  #hold(isHeld: boolean): void {
    write(this.#export, isHeld ? 'Stop' : 'Export video');
    for (const part of document.querySelectorAll<HTMLElement>('[data-live]')) {
      part.inert = isHeld;
    }
  }

  #lay(path: CameraPath): void {
    this.#path = path;
    this.#actions.lay(path);
    keepPath(this.#scenario, pathText(path));
    this.#anchor.value = path.anchor;
    this.#save.disabled = path.keys.length === 0;
    this.#clear.disabled = path.keys.length === 0;
    this.#keys.replaceChildren(...path.keys.map((key, index) => this.#row(key, index)));
    this.#say(path.keys.length === 0 ? 'No keys yet. Key K adds what is on the screen.' : '');
  }

  #addKey(): void {
    const key = this.#actions.view();
    if (key !== undefined) {
      this.#lay(withKey(this.#path, key));
    }
  }

  #say(what: string): void {
    write(this.#note, what);
  }

  /** One key: its time, its lens, and what to do with it. */
  #row({ timeS, fovDeg }: PathKey, index: number): HTMLTableRowElement {
    const row = document.createElement('tr');
    const cells = [String(index + 1), `${timeS.toFixed(3)} s`, `${fovDeg.toFixed(0)}°`];
    row.append(
      ...cells.map((text) => {
        const cell = document.createElement('td');
        cell.append(text);
        return cell;
      }),
    );
    const does = [
      [
        'Go',
        (): void => {
          this.#actions.seek(timeS);
        },
      ],
      [
        'Remove',
        (): void => {
          this.#lay(withoutKey(this.#path, timeS));
        },
      ],
    ] as const;
    for (const [name, action] of does) {
      const [cell, press] = [document.createElement('td'), document.createElement('button')];
      press.type = 'button';
      press.append(name);
      press.setAttribute('aria-label', `${name} key ${String(index + 1)}`);
      press.addEventListener('click', action);
      cell.append(press);
      row.append(cell);
    }
    return row;
  }

  #listen(): void {
    const add = button('path-key');
    add.addEventListener('click', () => {
      this.#addKey();
    });
    addEventListener('keydown', (event) => {
      const { code, ctrlKey, metaKey, altKey, repeat } = event;
      if (code === 'KeyK' && !(ctrlKey || metaKey || altKey || repeat) && !isWrittenIn(event)) {
        this.#addKey();
      }
    });
    this.#clear.addEventListener('click', () => {
      this.#lay({ ...this.#path, keys: [] });
    });
    this.#save.addEventListener('click', () => {
      offerDownload(`${this.#scenario}-path.json`, jsonFile(pathText(this.#path)));
    });
    this.#anchor.addEventListener('change', () => {
      const anchor = ANCHORS.find((name) => name === this.#anchor.value) ?? NO_PATH.anchor;
      this.#lay({ ...this.#path, anchor });
    });
    this.#anchor.disabled = false;
    add.disabled = false;
  }

  /** Has the button `press` ask for a file in the field `files`, and gives its text to `take`. */
  #opens(press: string, files: string, take: (text: string) => void): void {
    const [open, chosen] = [button(press), field(files)];
    open.addEventListener('click', () => {
      chosen.click();
    });
    chosen.addEventListener('change', () => {
      const [file] = chosen.files ?? [];
      // The same file can be chosen again.
      const text = file?.text();
      chosen.value = '';
      text?.then(take).catch((error: unknown) => {
        this.#say(reasonOf(error));
      });
    });
    open.disabled = false;
  }
}
