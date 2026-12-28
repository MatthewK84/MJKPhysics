/** The parts of index.html, by id. */

/** The element with this id, which index.html has. */
export function element(id: string): HTMLElement {
  const found = document.getElementById(id);
  if (found === null) {
    throw new Error(`index.html has no element #${id}`);
  }
  return found;
}

/** The menu with this id. */
export function menu(id: string): HTMLSelectElement {
  const found = element(id);
  if (!(found instanceof HTMLSelectElement)) {
    throw new Error(`#${id} in index.html is not a menu`);
  }
  return found;
}

/** The field with this id. */
export function field(id: string): HTMLInputElement {
  const found = element(id);
  if (!(found instanceof HTMLInputElement)) {
    throw new Error(`#${id} in index.html is not a field`);
  }
  return found;
}

/** The button with this id. */
export function button(id: string): HTMLButtonElement {
  const found = element(id);
  if (!(found instanceof HTMLButtonElement)) {
    throw new Error(`#${id} in index.html is not a button`);
  }
  return found;
}

/** Changes an element's text only when it differs, so that an idle page costs no layout. */
export function write(target: HTMLElement, text: string): void {
  if (target.textContent !== text) {
    target.replaceChildren(text);
  }
}

/** True if a key pressed now belongs to a field or menu and not to the flight. */
export function isFilledIn({ target }: Event): boolean {
  return target instanceof HTMLInputElement || target instanceof HTMLSelectElement;
}

/** True if a letter or digit pressed now belongs to a field or menu. A slider has no use for them. */
export function isWrittenIn(event: Event): boolean {
  const { target } = event;
  return isFilledIn(event) && !(target instanceof HTMLInputElement && target.type === 'range');
}

/** Offers `contents` as a download called `name`. */
export function offerDownload(name: string, contents: Blob): void {
  const link = document.createElement('a');
  const address = URL.createObjectURL(contents);
  link.href = address;
  link.download = name;
  link.click();
  URL.revokeObjectURL(address);
}

/** A JSON file with this `text`. */
export function jsonFile(text: string): Blob {
  return new Blob([text], { type: 'application/json' });
}
