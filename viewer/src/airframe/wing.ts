/**
 * Wings, tails and fins, lofted from one airfoil section to the next, and their control surfaces (#52).
 *
 * A control surface is cut out of its wing at the hinge. Its front is round about the hinge, so there is
 * no gap when it turns, and the wing is closed where it was cut.
 */
import type { BufferGeometry } from 'three/webgpu';
import { mergeGeometries } from 'three/addons/utils/BufferGeometryUtils.js';

import type { NedVector } from '../frames.ts';
import { filling, skin, surface } from './loft.ts';
import type { Corner, Texture } from './loft.ts';
import type { AirframeShape, SectionPoint, WingSection, WingStrip } from './shape.ts';
import { cross, dot, minus, moved } from './vectors.ts';

/** From the trailing edge over the top to the front and back, in chords. */
type Outline = readonly SectionPoint[];
type Ends = WingStrip['ends'];

/** Corners of the round front of a control surface, without its first and last. */
const NOSE_CORNERS = 7;

/** The place of `point` of the section. */
export function sectionPlace(
  { leadingEdge, aft, up }: WingSection,
  point: SectionPoint,
): NedVector {
  return moved(moved(leadingEdge, aft, point[0]), up, point[1]);
}

/** Where the outline crosses `hinge` between two of its points. */
function crossing(one: SectionPoint, other: SectionPoint, hinge: number): SectionPoint {
  const share = (hinge - one[0]) / (other[0] - one[0]);
  return [hinge, one[1] + share * (other[1] - one[1])];
}

/**
 * The round front between the outline's `top` and `bottom` at the hinge. Its flat sides touch the circle
 * from outside, so no light comes through beside it when it turns.
 */
function nose(top: SectionPoint, bottom: SectionPoint): Outline {
  const middle = (top[1] + bottom[1]) / 2;
  const radius = (top[1] - bottom[1]) / 2 / Math.cos(Math.PI / 2 / (NOSE_CORNERS + 1));
  return Array.from({ length: NOSE_CORNERS }, (_, corner) => {
    const angle = Math.PI / 2 + (Math.PI * (corner + 1)) / (NOSE_CORNERS + 1);
    return [top[0] + radius * Math.cos(angle), middle + radius * Math.sin(angle)];
  });
}

/** The outline of what stays, and of what turns, of a `section` cut at `hinge`. */
export function cut(section: Outline, hinge: number): { fixed: Outline; turning: Outline } {
  const first = section.findIndex(([aft]) => aft < hinge);
  const ahead = section.filter(([aft]) => aft < hinge);
  const after = first + ahead.length;
  const [above, front, back, below] = [first - 1, first, after - 1, after].map(
    (place) => section[place],
  );
  if (above === undefined || front === undefined || back === undefined || below === undefined) {
    // The whole of it turns.
    return { fixed: [], turning: section };
  }
  const top = crossing(above, front, hinge);
  const bottom = crossing(back, below, hinge);
  const behind = (part: Outline): Outline => part.filter(([aft]) => aft > hinge);
  return {
    fixed: [top, ...ahead, bottom],
    turning: [
      ...behind(section.slice(0, first)),
      top,
      ...nose(top, bottom),
      bottom,
      ...behind(section.slice(after)),
    ],
  };
}

/** A flat face at `end`, over the whole `outline`. */
function endFace(end: WingSection, outline: Outline, turned: boolean): BufferGeometry {
  const chordM = Math.hypot(...end.aft);
  const corners = outline.map((point): Corner => {
    const [aft, up] = point;
    return { place: sectionPlace(end, point), texture: [aft * chordM, up * chordM] };
  });
  const index = filling(outline);
  return surface(corners, turned ? index.toReversed() : index);
}

/** The solid between the two `ends` with this `outline`. */
function solid(ends: Ends, outline: Outline): BufferGeometry {
  const [inner, outer] = ends;
  const along = minus(outer.leadingEdge, inner.leadingEdge);
  const alongM = Math.hypot(...along);
  // The outline runs counterclockwise about this direction.
  const turned = dot(along, cross(inner.aft, inner.up)) < 0;
  const ring = (end: WingSection, atM: number, points: Outline): readonly Corner[] => {
    const chordM = Math.hypot(...end.aft);
    return points.map((point) => {
      const texture: Texture = [atM, point[0] * chordM];
      return { place: sectionPlace(end, point), texture };
    });
  };
  const over = (points: Outline): BufferGeometry =>
    skin([ring(inner, 0, points), ring(outer, alongM, points)], turned);
  const [first, last] = [outline[0], outline.at(-1)];
  const open = first !== undefined && last !== undefined && first[1] - last[1] > 0;
  return mergeGeometries([
    over(outline),
    // Its flat back, where it was cut or its trailing edge is blunt.
    ...(open ? [over([last, first])] : []),
    endFace(inner, outline, !turned),
    endFace(outer, outline, turned),
  ]);
}

function stripsOf({ wings }: AirframeShape): readonly { strip: WingStrip; section: Outline }[] {
  return wings.flatMap(({ section, strips }) => strips.map((strip) => ({ strip, section })));
}

/** Everything of the wings that does not turn. */
export function fixedWings(shape: AirframeShape): readonly BufferGeometry[] {
  return stripsOf(shape).flatMap(({ strip: { ends, flap }, section }) => {
    const outline = flap === undefined ? section : cut(section, flap.hinge).fixed;
    return outline.length === 0 ? [] : [solid(ends, outline)];
  });
}

/** The control surface with this `index` where it is at an angle of 0; undefined if no wing has it. */
export function controlSurface(shape: AirframeShape, index: number): BufferGeometry | undefined {
  const parts = stripsOf(shape).flatMap(({ strip: { ends, flap }, section }) =>
    flap?.surface === index ? [solid(ends, cut(section, flap.hinge).turning)] : [],
  );
  return parts.length === 0 ? undefined : mergeGeometries([...parts]);
}
