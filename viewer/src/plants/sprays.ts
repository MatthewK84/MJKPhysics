/**
 * A picture of leaves, for the cards that a plant's foliage is made of (#63): on its left half a pine's
 * twig with needles, on its right a tuft of a shrub's leaves. Red is how light a point is, green how much
 * of it is wood, and alpha whether there is anything.
 */
import { DataTexture, LinearFilter, LinearMipmapLinearFilter, RGBAFormat } from 'three/webgpu';

import { mulberry32 } from '../ground/random.ts';

/** Points along each half's side. */
export const SPRAY_POINTS = 256;

/** A stroke from one place to another, in halves of the picture, thinner toward its end. */
interface Stroke {
  readonly from: readonly [number, number];
  readonly to: readonly [number, number];
  readonly halfWidth: number;
  /** How light it is, 0 to 1, and whether it is wood. */
  readonly light: number;
  readonly isWood: boolean;
  /** Whether it is widest in its middle, as a leaf is. */
  readonly isLeaf: boolean;
}

function needles(random: () => number): readonly Stroke[] {
  const twig = (from: Stroke['from'], to: Stroke['to'], halfWidth: number): Stroke => ({
    from,
    to,
    halfWidth,
    light: 0.5,
    isWood: true,
    isLeaf: false,
  });
  const twigs = [
    twig([0.01, 0.5], [0.93, 0.5], 0.012),
    ...[0.18, 0.32, 0.46, 0.6, 0.74].flatMap((along) =>
      [-1, 1].map((side) => {
        const reach = 0.42 * (1 - along * 0.75);
        return twig([along, 0.5], [along + reach * 0.75, 0.5 + side * reach], 0.007);
      }),
    ),
  ];
  const onTwigs = twigs.flatMap(({ from, to }) => {
    const length = Math.hypot(to[0] - from[0], to[1] - from[1]);
    const angle = Math.atan2(to[1] - from[1], to[0] - from[0]);
    return Array.from({ length: Math.round(length * 150) }, (_, index): Stroke => {
      const along = (index + random()) / (length * 150);
      const foot = [
        from[0] + (to[0] - from[0]) * along,
        from[1] + (to[1] - from[1]) * along,
      ] as const;
      const out = angle + (index % 2 === 0 ? 1 : -1) * (0.45 + 0.5 * random());
      const long = 0.075 + 0.035 * random();
      return {
        from: foot,
        to: [foot[0] + Math.cos(out) * long, foot[1] + Math.sin(out) * long],
        halfWidth: 0.0045,
        light: 0.35 + 0.65 * random(),
        isWood: false,
        isLeaf: false,
      };
    });
  });
  return [...twigs, ...onTwigs];
}

function leaves(random: () => number): readonly Stroke[] {
  return Array.from({ length: 150 }, (): Stroke => {
    const [angle, away] = [2 * Math.PI * random(), 0.4 * Math.sqrt(random())];
    const foot = [0.5 + away * Math.cos(angle), 0.5 + away * Math.sin(angle)] as const;
    const out = angle + 2.4 * (random() - 0.5);
    const long = 0.07 + 0.03 * random();
    return {
      from: foot,
      to: [foot[0] + Math.cos(out) * long, foot[1] + Math.sin(out) * long],
      halfWidth: 0.019,
      light: 0.3 + 0.7 * random(),
      isWood: false,
      isLeaf: true,
    };
  });
}

/** The share of a stroke's way at which a place is nearest to it, and whether the stroke covers it. */
function covers({ from, to, halfWidth, isLeaf }: Stroke, x: number, y: number): boolean {
  const [right, up] = [to[0] - from[0], to[1] - from[1]];
  const share = ((x - from[0]) * right + (y - from[1]) * up) / (right * right + up * up);
  if (share < 0 || share > 1) {
    return false;
  }
  const away = Math.hypot(x - from[0] - share * right, y - from[1] - share * up);
  const wide = isLeaf ? Math.sin(Math.PI * share ** 0.8) : 1 - 0.6 * share;
  return away < halfWidth * wide;
}

/** Paints `stroke` on the half of the picture that starts at column `start`. */
function draw(picture: Uint8Array, start: number, stroke: Stroke): void {
  const reach = stroke.halfWidth;
  const range = (axis: 0 | 1): readonly number[] => {
    const [one, other] = [stroke.from[axis], stroke.to[axis]];
    const first = Math.max(Math.floor((Math.min(one, other) - reach) * SPRAY_POINTS), 1);
    const last = Math.min(
      Math.ceil((Math.max(one, other) + reach) * SPRAY_POINTS),
      SPRAY_POINTS - 2,
    );
    return Array.from({ length: Math.max(last - first + 1, 0) }, (_, index) => first + index);
  };
  const columns = range(0);
  for (const row of range(1)) {
    const y = (row + 0.5) / SPRAY_POINTS;
    for (const column of columns.filter((own) => covers(stroke, (own + 0.5) / SPRAY_POINTS, y))) {
      const point = 4 * (row * 2 * SPRAY_POINTS + start + column);
      picture.set([255 * stroke.light, stroke.isWood ? 255 : 0, 0, 255], point);
    }
  }
}

/** The points of the picture, row after row. */
export function sprayPoints(): Uint8Array<ArrayBuffer> {
  const picture = new Uint8Array(4 * 2 * SPRAY_POINTS * SPRAY_POINTS);
  // What is empty is as light as a leaf, so that no leaf gets a dark edge from it.
  for (let point = 0; point < picture.length; point += 4) {
    picture[point] = 150;
  }
  const random = mulberry32(63);
  for (const [half, strokes] of [needles(random), leaves(random)].entries()) {
    for (const stroke of strokes) {
      draw(picture, half * SPRAY_POINTS, stroke);
    }
  }
  return picture;
}

export function sprayPicture(): DataTexture {
  const picture = new DataTexture(sprayPoints(), 2 * SPRAY_POINTS, SPRAY_POINTS, RGBAFormat);
  picture.magFilter = LinearFilter;
  picture.minFilter = LinearMipmapLinearFilter;
  picture.generateMipmaps = true;
  picture.anisotropy = 4;
  picture.needsUpdate = true;
  return picture;
}
