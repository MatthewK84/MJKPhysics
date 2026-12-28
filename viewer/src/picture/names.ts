/** The effects by name, so that each can be left out (#66). */
import type { Quality } from '../quality/tiers.ts';

/** In the order of the list on the page. */
export const EFFECT_NAMES = ['shade', 'history', 'glare', 'motion', 'focus', 'fringes'] as const;

export type EffectName = (typeof EFFECT_NAMES)[number];

/** What a level of quality is without each effect. */
const WITHOUT: Readonly<Record<EffectName, Partial<Quality>>> = {
  shade: { occlusionSamples: 0 },
  history: { edges: 'samples' },
  glare: { glare: false },
  motion: { motionSamples: 0 },
  focus: { focusSamples: 0 },
  fringes: { fringes: false },
};

/** Whether `quality` has the effect called `name`. */
export function has(quality: Quality, name: EffectName): boolean {
  const { edges, occlusionSamples, glare, motionSamples, focusSamples, fringes } = quality;
  return {
    shade: occlusionSamples > 0,
    history: edges === 'history',
    glare,
    motion: motionSamples > 0,
    focus: focusSamples > 0,
    fringes,
  }[name];
}

/** `quality` without the effects in `left`. One that it doesn't have makes no difference. */
export function without(quality: Quality, left: readonly EffectName[]): Quality {
  const gone = left.filter((name) => has(quality, name));
  return gone.reduce<Quality>((rest, name) => ({ ...rest, ...WITHOUT[name] }), quality);
}

/** The effects that `text` names, with commas between them. Fails, with the names there are, at any other. */
export function effectsCalled(text: string | null): readonly EffectName[] {
  if (text === null || text === '') {
    return [];
  }
  return text.split(',').map((part) => {
    const found = EFFECT_NAMES.find((name) => name === part);
    if (found === undefined) {
      throw new Error(
        `There is no effect called "${part}". Choose from: ${EFFECT_NAMES.join(', ')}.`,
      );
    }
    return found;
  });
}
