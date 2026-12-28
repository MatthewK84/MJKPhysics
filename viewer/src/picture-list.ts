/** The list behind the button "Picture": how the scene is lit and drawn (#64). */
import { CLOUD_NAMES, cloudsCalled } from './clouds/cover.ts';
import { HOURS, clock } from './light/time-of-day.ts';
import type { Weather } from './outdoors.ts';
import { button, element, field, isFilledIn, menu, write } from './page.ts';
import { FOG_NAMES, fogCalled } from './sky/fog.ts';

/** The menu called `id`, which has to offer `names`. */
function menuOf(id: string, names: readonly string[]): HTMLSelectElement {
  const found = menu(id);
  if (Array.from(found.options, ({ value }) => value).join() !== names.join()) {
    throw new Error(`the menu #${id} in index.html has other entries than there are`);
  }
  return found;
}

/** Shows the weather `first` on the page, and calls `change` with each one that is chosen. */
export function offerWeathers(first: Weather, change: (weather: Weather) => void): void {
  const [hour, shown] = [field('hour'), element('hour-shown')];
  const [fog, clouds] = [menuOf('fog', FOG_NAMES), menuOf('clouds', CLOUD_NAMES)];
  hour.min = String(HOURS.first);
  hour.max = String(HOURS.last);
  hour.step = 'any';
  hour.value = String(first.hour);
  [fog.value, clouds.value] = [first.fog, first.clouds];
  write(shown, clock(first.hour));
  const tell = (): void => {
    write(shown, clock(Number(hour.value)));
    change({
      hour: Number(hour.value),
      fog: fogCalled(fog.value),
      clouds: cloudsCalled(clouds.value),
    });
  };
  hour.addEventListener('input', () => {
    hour.value = String(Math.round(Number(hour.value) / HOURS.step) * HOURS.step);
    tell();
  });
  hour.disabled = false;
  for (const choice of [fog, clouds]) {
    choice.addEventListener('change', tell);
    choice.disabled = false;
  }
}

/** Has the button and the key P open and close the list. */
export function openWithButton(): void {
  const [toggle, list] = [button('picture'), element('picture-list')];
  const turn = (): void => {
    list.hidden = !list.hidden;
    toggle.setAttribute('aria-expanded', String(!list.hidden));
  };
  toggle.addEventListener('click', turn);
  addEventListener('keydown', (event) => {
    const { code, ctrlKey, metaKey, altKey, repeat } = event;
    if (code === 'KeyP' && !(ctrlKey || metaKey || altKey || repeat) && !isFilledIn(event)) {
      turn();
    }
  });
  toggle.disabled = false;
}
