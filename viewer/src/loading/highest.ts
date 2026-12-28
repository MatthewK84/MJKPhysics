/** The highest number of what an overlay shows, for the list (#68). */
import type { Loads } from './loads.ts';

const DEGREES = 180 / Math.PI;

/** The highest pressure (Pa), induced velocity (m/s), lift per meter (N/m) or angle (degrees) in `loads`. */
export function highestOf(
  name: 'disks' | 'flow' | 'lift' | 'tufts',
  loads: Loads | undefined,
): number {
  const rotors = loads?.rotors.flatMap((disk) => disk ?? []) ?? [];
  const strips = loads?.wing?.strips ?? [];
  const numbers = {
    disks: (): readonly number[] => rotors.map(({ pressurePa }) => Math.max(...pressurePa)),
    flow: (): readonly number[] => rotors.map(({ inducedMS }) => Math.max(...inducedMS)),
    lift: (): readonly number[] => strips.map(({ liftNM }) => liftNM),
    tufts: (): readonly number[] => strips.map(({ alphaRad }) => alphaRad * DEGREES),
  }[name]();
  return numbers.length === 0 ? Number.NaN : Math.max(...numbers);
}
