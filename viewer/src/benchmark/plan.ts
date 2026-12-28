/** What the benchmark draws: every level of quality, each with several views (#71). */
import { TIERS } from '../quality/tiers.ts';
import type { Tier } from '../quality/tiers.ts';

/** A view that is timed. */
export interface View {
  readonly name: string;
  /** The part of the viewer's address that asks for it. */
  readonly query: string;
}

/** One level with one view. */
export interface Step {
  readonly tier: Tier;
  readonly view: View;
}

/** The picture's size everywhere, whatever the screen. */
export const SIZE = '1920x1080';

/** A multirotor and a wing from behind, one right above the hills (#62), and the view that is drawn twice to bend it. */
const VIEWS: readonly View[] = [
  { name: 'Quadrotor, chase', query: 'scenario=square' },
  { name: 'Fixed wing, chase', query: 'scenario=fixed-wing/x8-rectangle' },
  { name: 'Fixed wing, foothills', query: 'scenario=fixed-wing/x8-foothills' },
  { name: 'Quadrotor, fisheye', query: 'scenario=square&camera=fpv&lens=fisheye' },
];

export const STEPS: readonly Step[] = TIERS.flatMap((tier) =>
  VIEWS.map((view) => ({ tier, view })),
);

/** The viewer's address, beside this page, for `step`. The rest of this page's address goes along. */
export function addressOfStep({ tier, view }: Step, graphics: string | null): string {
  const chosen = graphics === null ? '' : `&graphics=${encodeURIComponent(graphics)}`;
  return `./index.html?${view.query}&quality=${tier}&size=${SIZE}&timing=on&instruments=off${chosen}`;
}
