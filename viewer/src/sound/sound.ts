/**
 * The aircraft's sound, which the button **Sound** and the key N turn on and off (#69). It is off at first:
 * browsers let a page make a sound only once somebody has clicked on it.
 */
import type { AirframeShape } from '../airframe/shape.ts';
import { button, isFilledIn } from '../page.ts';
import { carriersOf, gainFor, momentOf } from './listener.ts';
import type { Hearing } from './listener.ts';
import type { Moment } from './mix.ts';
import worklet from './worklet.ts?worker&url';

/** Starts the sound's own thread in `context`, and returns what it hears moments with. */
export async function rotorsIn(context: BaseAudioContext): Promise<AudioWorkletNode> {
  await context.audioWorklet.addModule(worklet);
  const node = new AudioWorkletNode(context, 'rotors', { numberOfInputs: 0 });
  node.connect(context.destination);
  return node;
}

/** What makes the sound, once it has been asked for. */
interface Speaker {
  readonly context: AudioContext;
  readonly node: AudioWorkletNode;
}

export class Sound {
  readonly #button = button('sound');
  #aircraft: ((hearing: Hearing) => Moment) | undefined;
  #speaker: Speaker | undefined;
  /** Goes on once the speaker is there. Two quick clicks start one. */
  #started: Promise<void> | undefined;
  #isOn = false;

  constructor() {
    const turn = (): void => {
      this.#turn().catch((error: unknown) => {
        this.#button.disabled = true;
        this.#button.title = `There is no sound: ${String(error)}`;
        this.#say(false);
      });
    };
    this.#button.addEventListener('click', turn);
    addEventListener('keydown', (event) => {
      const { code, ctrlKey, metaKey, altKey, repeat } = event;
      if (code === 'KeyN' && !(ctrlKey || metaKey || altKey || repeat) && !isFilledIn(event)) {
        this.#button.click();
      }
    });
    // A page that nobody sees draws no pictures, so the sound would stay as it was.
    document.addEventListener('visibilitychange', () => {
      this.#rest().catch(() => undefined);
    });
  }

  /** An aircraft of `shape` flies from now on. */
  begin(shape: AirframeShape): void {
    const [carriers, gain] = [carriersOf(shape), gainFor(shape)];
    this.#aircraft = (hearing): Moment => momentOf(carriers, gain, hearing);
    this.#button.disabled = false;
  }

  /** Sounds as the moment that a picture shows. */
  frame(hearing: Hearing): void {
    if (this.#isOn && this.#aircraft !== undefined) {
      this.#speaker?.node.port.postMessage(this.#aircraft(hearing));
    }
  }

  async #turn(): Promise<void> {
    this.#say(!this.#isOn);
    this.#started ??= this.#start();
    await this.#started;
    await this.#rest();
  }

  async #start(): Promise<void> {
    const context = new AudioContext({ latencyHint: 'interactive' });
    this.#speaker = { context, node: await rotorsIn(context) };
  }

  /** The computer makes no sound, and has no work with it, while it is off or nobody sees the page. */
  async #rest(): Promise<void> {
    const wanted = this.#isOn && !document.hidden;
    await (wanted ? this.#speaker?.context.resume() : this.#speaker?.context.suspend());
  }

  #say(isOn: boolean): void {
    this.#isOn = isOn;
    this.#button.setAttribute('aria-pressed', String(isOn));
  }
}
