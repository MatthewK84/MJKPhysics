/** Chooses what flies: the menu of scenarios, the seed, and the link that shares both. */
import { SEED_RULE, addressOf, linkTo, seedOf } from './address.ts';
import type { FlightName } from './address.ts';
import { button, field, menu, write } from './page.ts';
import type { AircraftScenarios } from './physics/scenario-files.ts';

/** How long the button says what became of the link. */
const TOLD_MS = 2000;

/** One aircraft's scenarios, as a part of the menu. */
function groupOf({ aircraft, scenarios }: AircraftScenarios): HTMLOptGroupElement {
  const group = document.createElement('optgroup');
  group.label = aircraft;
  group.append(...scenarios.map((name) => new Option(name, name)));
  return group;
}

/** Another choice opens another address, so the address always says what flies. */
export class Chooser {
  readonly #scenario = menu('scenario');
  readonly #seed = field('seed');
  readonly #link = button('link');
  readonly #says = this.#link.textContent;
  /** The flight was opened from a file, so neither another seed nor a link leads to it. */
  readonly #opened: boolean;
  #flight: FlightName | undefined;
  #told: number | undefined;

  constructor(opened: boolean) {
    this.#opened = opened;
    this.#scenario.addEventListener('change', () => {
      location.assign(addressOf(location.href, this.#scenario.value));
    });
    this.#seed.addEventListener('input', () => {
      this.#seed.setCustomValidity('');
    });
    this.#seed.addEventListener('change', () => {
      this.#reseed();
    });
    this.#link.addEventListener('click', () => {
      this.#share().catch(() => {
        this.#tell('In the address');
      });
    });
  }

  /** Shows the scenario's name until there is a menu to choose from. */
  begin(scenario: string): void {
    this.#scenario.replaceChildren(new Option(scenario, scenario));
    this.#scenario.title = scenario;
  }

  /** Offers every scenario there is, by aircraft. */
  offer(library: readonly AircraftScenarios[]): void {
    const { value } = this.#scenario;
    this.#scenario.replaceChildren(...library.map(groupOf));
    // A name that is not in the menu leaves it blank, for another choice.
    this.#scenario.value = value;
    if (this.#opened) {
      const own = new Option(`${value} (opened)`, value, true, true);
      this.#scenario.prepend(own);
    }
    this.#scenario.disabled = false;
  }

  /** Shows what flies. */
  flying(flight: FlightName): void {
    this.#flight = flight;
    this.#seed.value = String(flight.seed);
    this.#seed.disabled = this.#opened;
    this.#link.disabled = this.#opened;
  }

  /** Flies the same scenario with the seed in the field. */
  #reseed(): void {
    const seed = seedOf(this.#seed.value);
    if (seed === undefined) {
      this.#seed.setCustomValidity(`The seed is ${SEED_RULE}.`);
      this.#seed.reportValidity();
      return;
    }
    if (this.#flight !== undefined && seed !== this.#flight.seed) {
      location.assign(linkTo(location.href, { ...this.#flight, seed }));
    }
  }

  /** Puts the link in the address, and in the clipboard if the browser allows it. */
  async #share(): Promise<void> {
    if (this.#flight === undefined) {
      return;
    }
    const link = linkTo(location.href, this.#flight);
    history.replaceState(null, '', link);
    await navigator.clipboard.writeText(link);
    this.#tell('Copied');
  }

  #tell(what: string): void {
    window.clearTimeout(this.#told);
    write(this.#link, what);
    this.#told = window.setTimeout(() => {
      write(this.#link, this.#says);
    }, TOLD_MS);
  }
}
