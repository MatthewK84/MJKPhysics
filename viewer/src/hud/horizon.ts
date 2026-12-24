/** The attitude indicator: the horizon as it looks from the vehicle (#40). */

const SVG = 'http://www.w3.org/2000/svg';
/** The drawing is 100 units wide, and one of them is a degree of pitch. */
const RUNGS_DEG = [-80, -70, -60, -50, -40, -30, -20, -10, 10, 20, 30, 40, 50, 60, 70, 80];
/** Half the length of a rung, and of one with a number. */
const [SHORT, LONG] = [7, 14];

function shape(
  tag: string,
  className: string,
  values: Readonly<Record<string, number>>,
): SVGElement {
  const made = document.createElementNS(SVG, tag);
  made.setAttribute('class', className);
  for (const [name, value] of Object.entries(values)) {
    made.setAttribute(name, String(value));
  }
  return made;
}

/** The line at `pitchDeg`, with its number at every third. */
function rung(pitchDeg: number): readonly SVGElement[] {
  const numbered = pitchDeg % 30 === 0;
  const half = numbered ? LONG : SHORT;
  const line = shape('line', 'rung', { x1: -half, x2: half, y1: -pitchDeg, y2: -pitchDeg });
  if (!numbered) {
    return [line];
  }
  const label = shape('text', 'rung-label', { x: LONG + 3, y: -pitchDeg });
  label.textContent = String(pitchDeg);
  return [line, label];
}

/** How the horizon lies for a vehicle at this roll and pitch, as an SVG transform. */
export function horizonTransform(rollRad: number, pitchRad: number): string {
  const [roll, pitch] = [rollRad, pitchRad].map((angle) => ((angle * 180) / Math.PI).toFixed(2));
  // Banked right, the vehicle sees the horizon turned left; with its nose up, it sees it low.
  return `rotate(${String(-Number(roll))}) translate(0 ${pitch ?? '0'})`;
}

export class Horizon {
  readonly #world = shape('g', '', {});
  #shown = '';

  /** Draws into `place`, an SVG whose drawing goes from -50 to 50. */
  constructor(place: Element) {
    const wide = { x: -200, width: 400, height: 400 };
    this.#world.append(
      shape('rect', 'sky', { ...wide, y: -400 }),
      shape('rect', 'ground', { ...wide, y: 0 }),
      shape('line', 'rung', { x1: -200, x2: 200, y1: 0, y2: 0 }),
      ...RUNGS_DEG.flatMap(rung),
    );
    place.prepend(this.#world);
  }

  show(rollRad: number, pitchRad: number): void {
    const transform = horizonTransform(rollRad, pitchRad);
    if (transform !== this.#shown) {
      this.#shown = transform;
      this.#world.setAttribute('transform', transform);
    }
  }
}
