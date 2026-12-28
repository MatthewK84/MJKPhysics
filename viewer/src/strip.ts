/** The page's text: the status strip above the scene, and the message under it. */
import { CAMERA_NAMES, cameraCalled } from './cameras/names.ts';
import type { CameraName } from './cameras/names.ts';
import type { FrameRate } from './frame-rate.ts';
import { element, menu, write } from './page.ts';
import { TIERS, tierCalled } from './quality/tiers.ts';
import type { Tier } from './quality/tiers.ts';

/** The menu with this id, whose entries' values are `names`. */
function menuOf(id: string, names: readonly string[]): HTMLSelectElement {
  const found = menu(id);
  const values = Array.from(found.options, ({ value }) => value);
  if (values.join() !== names.join()) {
    throw new Error(`the menu #${id} in index.html has other entries than there are`);
  }
  return found;
}

/** Shown where there is no value yet. */
const NONE = '–';

/** The entry of the menu that leaves the level to the page. */
const AUTOMATIC = 'auto';

/** Writes the flight's status. Everything it shows is given to it. */
export class Strip {
  readonly #status = element('status');
  readonly #age = element('age');
  readonly #time = element('time');
  readonly #rate = element('rate');
  readonly #slowest = element('slowest');
  readonly #graphics = element('graphics');
  readonly #fingerprint = element('fingerprint');
  readonly #camera = menuOf('camera', CAMERA_NAMES);
  readonly #quality = menuOf('quality', [AUTOMATIC, ...TIERS]);
  readonly #again = element('again');
  readonly #message = element('message');
  readonly #reason = element('reason');

  /** Before a flight's first state. */
  loading(): void {
    this.#say('Loading');
    write(this.#time, NONE);
    write(this.#fingerprint, NONE);
    this.#again.hidden = true;
  }

  /** The flight is under way. */
  flying(): void {
    this.#under('Flying');
  }

  /** The flight stands still. */
  paused(): void {
    this.#under('Paused');
  }

  /** The flight is under way, so there is no end to show, or no longer. */
  #under(status: string): void {
    this.#say(status);
    write(this.#fingerprint, NONE);
    this.#again.hidden = true;
  }

  /** The flight should be under way, but was last heard from `ageMs` ago. */
  stale(ageMs: number): void {
    write(this.#status, 'Stale');
    write(this.#age, `${(ageMs / 1000).toFixed(0)} s`);
  }

  /** Shows a status that is up to date. The age is on its own, so that only the status is read out. */
  #say(status: string): void {
    write(this.#status, status);
    write(this.#age, '');
  }

  /** The flight is over. */
  ended(fingerprint: string): void {
    this.#say('Ended');
    write(this.#fingerprint, fingerprint);
    this.#again.hidden = false;
  }

  /** The flight could not start or go on. */
  failed(reason: string): void {
    this.#say('Failed');
    write(this.#reason, reason);
    this.#again.hidden = true;
    this.#message.hidden = false;
  }

  showTime(timeS: number): void {
    write(this.#time, `${timeS.toFixed(1)} s`);
  }

  showGraphics(graphics: string): void {
    write(this.#graphics, graphics);
  }

  /** Says whether the scene has its photos and hills, or why it has to do without them. */
  showDetail(missing?: string): void {
    this.#graphics.dataset['detail'] = missing === undefined ? 'loaded' : 'missing';
    if (missing !== undefined) {
      write(this.#graphics, `${this.#graphics.textContent}, plain ground`);
      this.#graphics.title = `Some of the ground did not load: ${missing}`;
    }
  }

  showRate({ framesPerSecond, slowestMs }: FrameRate): void {
    write(this.#rate, `${framesPerSecond.toFixed(0)} fps`);
    write(this.#slowest, `${slowestMs.toFixed(0)} ms`);
  }

  /** Shows which camera is in use. */
  showCamera(name: CameraName): void {
    this.#camera.value = name;
  }

  /** Calls `action` with the camera that is chosen in the menu. */
  onCamera(action: (name: CameraName) => void): void {
    this.#camera.addEventListener('change', () => {
      action(cameraCalled(this.#camera.value));
    });
    this.#camera.disabled = false;
  }

  /**
   * Shows the level of quality in use, and calls `action` with another one that is chosen. None stands for the one
   * that the page chooses.
   */
  offerQuality(
    { asked, used }: Readonly<{ asked: Tier | undefined; used: Tier }>,
    action: (tier: Tier | undefined) => void,
  ): void {
    const [automatic] = this.#quality.options;
    if (asked === undefined && automatic !== undefined) {
      automatic.text = `Automatic: ${used}`;
    }
    this.#quality.value = asked ?? AUTOMATIC;
    this.#quality.addEventListener('change', () => {
      const { value } = this.#quality;
      action(value === AUTOMATIC ? undefined : tierCalled(value));
    });
    this.#quality.disabled = false;
  }

  /** Calls `action` when "Fly again" is pressed. */
  onAgain(action: () => void): void {
    this.#again.addEventListener('click', action);
  }

  /** Calls `action` when "Try again" is pressed, after a failure. */
  onRetry(action: () => void): void {
    element('retry').addEventListener('click', action);
  }
}
