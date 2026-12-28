/** The page's address, which says what to fly, so that a link to it is a link to the flight. */

/** The largest seed there is: the engine's seeds have 64 bits. */
const LARGEST_SEED = 0xffff_ffff_ffff_ffffn;

/** What two people have to agree on to watch the same flight. */
export interface FlightName {
  readonly scenario: string;
  readonly seed: bigint;
}

/** The seed that `text` writes in digits, if it is one. */
export function seedOf(text: string): bigint | undefined {
  const digits = /^\s*(\d{1,20})\s*$/.exec(text)?.[1];
  const seed = digits === undefined ? undefined : BigInt(digits);
  return seed === undefined || seed > LARGEST_SEED ? undefined : seed;
}

/** What to tell someone whose seed is none. */
export const SEED_RULE = `a whole number from 0 to ${String(LARGEST_SEED)}`;

/** `href` with the part after its question mark changed by `change`. */
function changed(href: string, change: (values: URLSearchParams) => void): string {
  const address = new URL(href);
  change(address.searchParams);
  // A slash and a colon may stand in this part of an address, and are easier to read as they are.
  address.search = address.search
    .replaceAll('%2F', '/')
    .replaceAll('%3A', ':')
    .replaceAll('%2C', ',');
  return address.href;
}

/** The address of another scenario, looked at as this one is but from its start, with its own seed. */
export function addressOf(href: string, scenario: string): string {
  return changed(href, (values) => {
    values.set('scenario', scenario);
    values.delete('seed');
    values.delete('at');
    values.delete('flight');
  });
}

/** The address of exactly this flight. The seed is in it even if it is the scenario's own. */
export function linkTo(href: string, { scenario, seed }: FlightName): string {
  return changed(href, (values) => {
    values.set('scenario', scenario);
    values.set('seed', String(seed));
  });
}

/** The address of the flight that was opened from a file in this tab, from its start. */
export function addressOfOpened(href: string): string {
  return changed(href, (values) => {
    for (const name of ['scenario', 'seed', 'at']) {
      values.delete(name);
    }
    values.set('flight', 'opened');
  });
}

/** The address of the same flight, drawn with the quality called `tier`, or with the one that the page chooses. */
export function addressWithQuality(href: string, tier: string | undefined): string {
  return changed(href, (values) => {
    if (tier === undefined) {
      values.delete('quality');
    } else {
      values.set('quality', tier);
    }
  });
}

/** The address of the same flight, drawn without the effects in `left`. */
export function addressWithout(href: string, left: readonly string[]): string {
  return changed(href, (values) => {
    if (left.length === 0) {
      values.delete('without');
    } else {
      values.set('without', left.join(','));
    }
  });
}

/** The address of the same flight, in the light of the time of day `light`, with this `fog` and these `clouds`. */
export function addressWithWeather(
  href: string,
  { light, fog, clouds }: Readonly<Record<'light' | 'fog' | 'clouds', string>>,
): string {
  return changed(href, (values) => {
    values.set('light', light);
    values.set('fog', fog);
    values.set('clouds', clouds);
  });
}
