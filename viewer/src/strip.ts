/** The page's text: the status strip above the scene, and the message under it. */
import { CAMERA_NAMES, cameraCalled } from './cameras/names.ts';
import type { CameraName } from './cameras/names.ts';
import type { FrameRate } from './frame-rate.ts';

/** The element with this id, which index.html has. */
function element(id: string): HTMLElement {
  const found = document.getElementById(id);
  if (found === null) {
    throw new Error(`index.html has no element #${id}`);
  }
  return found;
}

/** The menu of cameras, whose entries' values are the cameras' names. */
function cameraMenu(): HTMLSelectElement {
  const menu = element('camera');
  if (!(menu instanceof HTMLSelectElement)) {
    throw new Error('#camera in index.html is not a menu');
  }
  const values = Array.from(menu.options, ({ value }) => value);
  if (values.join() !== CAMERA_NAMES.join()) {
    throw new Error('the menu in index.html does not have the cameras there are');
  }
  return menu;
}

/** Changes an element's text only when it differs, so an idle strip costs no layout. */
function write(target: HTMLElement, text: string): void {
  if (target.textContent !== text) {
    target.replaceChildren(text);
  }
}

/** Shown where there is no value yet. */
const NONE = '–';

/** Writes the flight's status. Everything it shows is given to it. */
export class Strip {
  readonly #status = element('status');
  readonly #time = element('time');
  readonly #rate = element('rate');
  readonly #slowest = element('slowest');
  readonly #graphics = element('graphics');
  readonly #fingerprint = element('fingerprint');
  readonly #camera = cameraMenu();
  readonly #again = element('again');
  readonly #message = element('message');
  readonly #reason = element('reason');

  showScenario(scenario: string): void {
    write(element('scenario'), scenario);
    element('scenario').title = scenario;
  }

  /** Before a flight's first state. */
  loading(): void {
    write(this.#status, 'Loading');
    write(this.#time, NONE);
    write(this.#fingerprint, NONE);
    this.#again.hidden = true;
  }

  /** The flight is under way. */
  flying(): void {
    write(this.#status, 'Flying');
  }

  /** The flight stands still. */
  paused(): void {
    write(this.#status, 'Paused');
  }

  /** The flight is over. */
  ended(fingerprint: string): void {
    write(this.#status, 'Ended');
    write(this.#fingerprint, fingerprint);
    this.#again.hidden = false;
  }

  /** The flight could not start or go on. */
  failed(reason: string): void {
    write(this.#status, 'Failed');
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
