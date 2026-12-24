/** Waiting for the page's fonts, which the plots and the overlays' labels draw with. */

/** The fonts in styles/fonts.css. Every weight is in the one file, so any size and weight will do. */
const FONTS = ['16px Inter', "16px 'JetBrains Mono'"] as const;

/**
 * Settles once the fonts are there. One that does not arrive is no reason not to fly: the page then
 * uses the reader's own, as tokens.css lists them.
 */
export async function fontsLoaded(): Promise<void> {
  await Promise.allSettled(FONTS.map(async (font) => document.fonts.load(font)));
}
