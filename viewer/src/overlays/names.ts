/** The debug overlays, by name (#41). */

/** In the order of the list on the page. */
export const OVERLAYS = [
  'body',
  'world',
  'thrust',
  'drag',
  'force',
  'moment',
  'velocity',
  'surfaces',
  'centers',
  'trails',
  'disks',
  'flow',
  'lift',
  'tufts',
] as const;

export type OverlayName = (typeof OVERLAYS)[number];

/** The overlays in `text`, such as `thrust,trails`; every one for `all`, and none without a text. */
export function overlaysCalled(text: string | null): readonly OverlayName[] {
  if (text === null) {
    return [];
  }
  if (text === 'all') {
    return OVERLAYS;
  }
  return text.split(',').map((name) => {
    const found = OVERLAYS.find((overlay) => overlay === name);
    if (found === undefined) {
      throw new Error(`"overlays" must be all or some of ${OVERLAYS.join(',')}, not "${text}"`);
    }
    return found;
  });
}
