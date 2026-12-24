/** The bar under the scene: pause, step, speed, and any moment that has been flown (#40). */
import { button, element, field, isFilledIn, menu, write } from '../page.ts';

/** What the bar has the rest of the page do. */
export interface TimeActions {
  readonly pause: () => void;
  readonly resume: () => void;
  /** Fly this many milliseconds more, and stand still. */
  readonly step: (milliseconds: number) => void;
  readonly setSpeed: (speed: number) => void;
  /** Show this moment while the slider moves. */
  readonly look: (timeMs: number) => void;
  /** The slider stays at this moment: go there. */
  readonly seek: (timeMs: number) => void;
}

/** Where a flight is, in milliseconds of its time. */
export interface Moment {
  readonly timeMs: number;
  readonly flownMs: number;
  readonly lengthMs: number;
}

/** Whether the flight goes on, stands still, or can do neither. */
export type Going = 'running' | 'paused' | 'ended' | 'absent';

/** A step with Shift: from one reading of a pilot's sticks to the next. */
const LONG_STEP_MS = 20;

/** A held arrow key moves the slider many times a second. The flight follows once it rests. */
const REST_MS = 100;

export class TimeControls {
  readonly #actions: TimeActions;
  readonly #run = button('run');
  readonly #tick = button('tick');
  readonly #speed = menu('speed');
  readonly #moment = field('moment');
  readonly #flown = element('flown');
  readonly #clock = element('clock');
  #going: Going = 'absent';
  /** The moment to go to once the slider rests. */
  #waiting: { readonly timer: number; readonly timeMs: number } | undefined;

  constructor(actions: TimeActions) {
    this.#actions = actions;
    this.#listenToBar();
    this.#listenToKeys();
  }

  /** The speed that is chosen: 1 is real time. */
  get speed(): number {
    return Number(this.#speed.value);
  }

  /** Shows whether the flight goes on. */
  show(going: Going): void {
    this.#going = going;
    write(this.#run, going === 'paused' ? 'Play' : 'Pause');
    this.#run.disabled = going === 'absent' || going === 'ended';
    this.#tick.disabled = this.#run.disabled;
    this.#speed.disabled = going === 'absent';
    this.#moment.disabled = going === 'absent';
  }

  /** Shows the moment that is drawn, once for each picture. */
  showMoment({ timeMs, flownMs, lengthMs }: Moment): void {
    this.#moment.max = String(lengthMs);
    this.#moment.value = String(timeMs);
    this.#flown.style.setProperty('--flown', String(lengthMs === 0 ? 1 : flownMs / lengthMs));
    const [time, length] = [timeMs, lengthMs].map((ms) => (ms / 1000).toFixed(3));
    write(this.#clock, `${time ?? ''} / ${length ?? ''} s`);
  }

  /** Goes to the moment the slider was moved to, if it has not yet. */
  #settle(): void {
    if (this.#waiting !== undefined) {
      const { timer, timeMs } = this.#waiting;
      clearTimeout(timer);
      this.#waiting = undefined;
      this.#actions.seek(timeMs);
    }
  }

  #toggle(): void {
    this.#settle();
    if (this.#going === 'running') {
      this.#actions.pause();
    } else if (this.#going === 'paused') {
      this.#actions.resume();
    }
  }

  #step(milliseconds: number): void {
    this.#settle();
    if (this.#going === 'running' || this.#going === 'paused') {
      this.#actions.step(milliseconds);
    }
  }

  #listenToBar(): void {
    this.#run.addEventListener('click', () => {
      this.#toggle();
    });
    this.#tick.addEventListener('click', ({ shiftKey }) => {
      this.#step(shiftKey ? LONG_STEP_MS : 1);
    });
    this.#speed.addEventListener('change', () => {
      this.#actions.setSpeed(this.speed);
    });
    this.#moment.addEventListener('input', () => {
      this.#actions.look(Number(this.#moment.value));
    });
    this.#moment.addEventListener('change', () => {
      clearTimeout(this.#waiting?.timer);
      const timer = window.setTimeout(() => {
        this.#settle();
      }, REST_MS);
      this.#waiting = { timer, timeMs: Number(this.#moment.value) };
    });
    // The keys go back to the flight. Who moves the slider by its own keys keeps them.
    this.#moment.addEventListener('pointerup', () => {
      this.#moment.blur();
    });
  }

  #listenToKeys(): void {
    addEventListener('keydown', (event) => {
      const { ctrlKey, metaKey, altKey, target } = event;
      // The slider has no use for these keys itself.
      const typing = isFilledIn(event) && target !== this.#moment;
      if (!typing && !ctrlKey && !metaKey && !altKey) {
        this.#press(event);
      }
    });
  }

  #press(event: KeyboardEvent): void {
    const { code, shiftKey, repeat, target } = event;
    if (code === 'Period') {
      this.#step(shiftKey ? LONG_STEP_MS : 1);
    } else if (code === 'Space' && !repeat && !(target instanceof HTMLButtonElement)) {
      event.preventDefault();
      this.#toggle();
    }
  }
}
