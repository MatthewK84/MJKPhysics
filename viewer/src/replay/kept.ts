/**
 * What this tab keeps while the page opens again, as it does for another flight or quality: the flight that was
 * opened from a file, and the camera's path. Another tab has its own, and closing the tab forgets them.
 */
const FLIGHT = 'mjk-opened-flight';
const PATH = 'mjk-camera-path';

/** Keeps the run log `text`. Throws if the browser has no room for it. */
export function keepFlight(text: string): void {
  try {
    sessionStorage.setItem(FLIGHT, text);
  } catch (error) {
    throw new Error('The browser has no room to keep this flight.', { cause: error });
  }
}

/** The run log that was kept. */
export function keptFlight(): string {
  const text = sessionStorage.getItem(FLIGHT);
  if (text === null) {
    throw new Error('No flight was opened in this tab. Open its file again with the button Film.');
  }
  return text;
}

/**
 * Keeps the camera's path through `scenario` as text. False if the browser has no room for it: the path is still
 * there until the page opens again.
 */
export function keepPath(scenario: string, text: string): boolean {
  try {
    sessionStorage.setItem(`${PATH}:${scenario}`, text);
    return true;
  } catch {
    return false;
  }
}

/** The path that was kept for `scenario`; none if the browser keeps nothing for pages. */
export function keptPath(scenario: string): string | undefined {
  try {
    return sessionStorage.getItem(`${PATH}:${scenario}`) ?? undefined;
  } catch {
    return undefined;
  }
}
