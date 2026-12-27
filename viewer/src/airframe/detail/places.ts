/** Places on the skin of a fuselage and of a wing, for what is fixed to them. */
import type { NedVector } from '../../frames.ts';
import type { AirframeShape, CrossSection, SectionPoint, WingShape, WingStrip } from '../shape.ts';
import { between } from '../solids.ts';
import { sectionPlace } from '../wing.ts';

/** A place on a fuselage: how far along it from its nose, over its length, and how far around. */
export interface SkinPlace {
  readonly along: number;
  /** From the top toward the right. */
  readonly aroundRad: number;
}

type Fuselage = readonly CrossSection[];

function mixed(one: number, other: number, share: number): number {
  return one + (other - one) * share;
}

/** The cross-section `along` the fuselage. */
export function sectionAt(fuselage: Fuselage, along: number): CrossSection | undefined {
  const [nose, tail] = [fuselage[0], fuselage.at(-1)];
  if (nose === undefined || tail === undefined) {
    return undefined;
  }
  const forward = mixed(nose.center[0], tail.center[0], along);
  const next = fuselage.findIndex(({ center }) => center[0] <= forward);
  const [before, after] = [fuselage[Math.max(next - 1, 0)], fuselage[next]];
  if (before === undefined || after === undefined) {
    return tail;
  }
  const length = before.center[0] - after.center[0];
  const share = length === 0 ? 0 : (before.center[0] - forward) / length;
  return {
    center: between(before.center, after.center, share),
    widthM: mixed(before.widthM, after.widthM, share),
    heightM: mixed(before.heightM, after.heightM, share),
  };
}

/** The place on the skin, `outM` outside it. */
export function onSkin(fuselage: Fuselage, { along, aroundRad }: SkinPlace, outM = 0): NedVector {
  const section = sectionAt(fuselage, along);
  if (section === undefined) {
    return [0, 0, 0];
  }
  const { center, widthM, heightM } = section;
  return [
    center[0],
    center[1] + (widthM / 2 + outM) * Math.sin(aroundRad),
    center[2] - (heightM / 2 + outM) * Math.cos(aroundRad),
  ];
}

/** The widest fuselage: the one with everything in it. */
export function mainFuselage({ fuselages }: AirframeShape): Fuselage | undefined {
  const widest = (fuselage: Fuselage): number => Math.max(...fuselage.map(({ widthM }) => widthM));
  return fuselages.toSorted((one, other) => widest(other) - widest(one))[0];
}

/** How far a wing's strips reach to the side, at most. */
function reachOf({ strips }: WingShape): number {
  return Math.max(...strips.map(({ ends }) => Math.abs(ends[1].leadingEdge[1])));
}

/** The strip at the tip of the longest wing on the left, -1, or on the right, 1. */
export function tipStrip({ wings }: AirframeShape, side: number): WingStrip | undefined {
  const own = wings.filter(({ strips }) =>
    strips.some(({ ends }) => ends[1].leadingEdge[1] * side > 0),
  );
  return own.toSorted((one, other) => reachOf(other) - reachOf(one))[0]?.strips.at(-1);
}

/** How much of the ground `strip` covers seen from above, on the left, below 0, or on the right. */
function shareOf({ ends }: WingStrip): number {
  const [inner, outer] = ends;
  const meanChordM = (Math.hypot(...inner.aft) + Math.hypot(...outer.aft)) / 2;
  return meanChordM * (outer.leadingEdge[1] - inner.leadingEdge[1]);
}

/** The largest strip of the wings on the right: the one that carries most of the aircraft. */
export function mainStrip({ wings }: AirframeShape): WingStrip | undefined {
  return wings
    .flatMap(({ strips }) => strips)
    .toSorted((one, other) => shareOf(other) - shareOf(one))[0];
}

/** The place `out` along `strip` from its inner end, at `point` of its section. */
export function onStrip({ ends }: WingStrip, out: number, point: SectionPoint): NedVector {
  return between(sectionPlace(ends[0], point), sectionPlace(ends[1], point), out);
}

/** How high the upper or the lower side of a section is at `aft`, both in chords. */
export function heightAt(section: readonly SectionPoint[], aft: number, isUpper: boolean): number {
  const heights = section.flatMap(([from, low], point) => {
    const [to, high] = section[point + 1] ?? [from, low];
    const isAcross = from !== to && (from - aft) * (to - aft) <= 0;
    return isAcross ? [mixed(low, high, (aft - from) / (to - from))] : [];
  });
  if (heights.length === 0) {
    return 0;
  }
  return isUpper ? Math.max(...heights) : Math.min(...heights);
}
