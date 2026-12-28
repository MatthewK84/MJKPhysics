/** What is heard at the camera of an aircraft at one moment (#69). */
import { rotorsOf, spanM } from '../airframe/shape.ts';
import type { AirframeShape } from '../airframe/shape.ts';
import { dot, minus, turned } from '../airframe/vectors.ts';
import type { NedVector } from '../frames.ts';
import type { Pose } from '../interpolate.ts';
import type { Moment } from './mix.ts';
import { SOUND_MS, levelsOf } from './tones.ts';
import type { Heard } from './tones.ts';

/** A rotor's own numbers, which stay the same. */
interface Carrier {
  readonly radiusM: number;
  readonly blades: number;
  readonly hub: NedVector;
  readonly axis: NedVector;
}

const GRAVITY_M_S2 = 9.8;
/** An aircraft of its weight on such rotors, this many spans away, is ... */
const NEAR_SPANS = 3;
/** ... this loud, where 1 is all the computer can, ... */
const LOUDNESS = 0.2;
/** ... with tips at this part of the speed of sound, ... */
const TIP_MACH = 0.18;
/** ... heard from 60 degrees off its axis, above it. */
const AHEAD = 0.5;

/** The aircraft's rotors, in the order of its file. */
export function carriersOf(shape: AirframeShape): readonly Carrier[] {
  return shape.propellers
    .flatMap(({ radiusM, blades, rotors }) =>
      rotors.map(({ index, hub, axis }) => ({ index, radiusM, blades, hub, axis })),
    )
    .sort((one, other) => one.index - other.index);
}

/** What 1 Pa becomes, so that every aircraft is as loud from as many spans away. */
export function gainFor(shape: AirframeShape): number {
  const carriers = carriersOf(shape);
  const thrustN = (shape.massKg * GRAVITY_M_S2) / Math.max(rotorsOf(shape).length, 1);
  const loud = carriers.map(({ radiusM, blades }) => {
    const speedRadS = (TIP_MACH * SOUND_MS) / radiusM;
    const { tones, hiss } = levelsOf({ radiusM, blades, speedRadS, thrustN, ahead: AHEAD });
    return Math.hypot(...tones, hiss);
  });
  const pascals = Math.hypot(...loud) / (NEAR_SPANS * spanM(shape));
  return pascals > 0 ? LOUDNESS / pascals : 0;
}

/** What `carrier`, turning as in `pose`, is for an ear at `ear` in world axes; `rate` is the flight's speed. */
function heard(
  carrier: Carrier,
  { pose, ear, rate }: Hearing,
  index: number,
): Moment['rotors'][number] {
  const { radiusM, blades } = carrier;
  const { position, attitude, rotors, air } = pose;
  const way = minus(minus(ear, position), turned(attitude, carrier.hub));
  const distanceM = Math.max(Math.hypot(...way), 1e-3);
  // What is heard now was sent when the aircraft was farther off, if it comes closer: Eq. (SOUND-5).
  const closing = (dot(way, air.velocityMS) * rate) / distanceM;
  const sentFromM = distanceM / (1 - Math.min(closing / SOUND_MS, 0.9));
  const along = dot(way, turned(attitude, carrier.axis));
  const isBare = rotors[index]?.isBare === true;
  const speedRadS = isBare ? 0 : (rotors[index]?.speedRadS ?? 0);
  const thrustN = air.thrustsN[index] ?? 0;
  const rotor: Heard = { radiusM, blades, speedRadS, thrustN, ahead: along / distanceM };
  return {
    shaftHz: (Math.abs(speedRadS) * rate) / (2 * Math.PI),
    blades,
    levels: levelsOf(rotor),
    distanceM: sentFromM,
  };
}

/** A moment and where it is heard. */
export interface Hearing {
  readonly pose: Pose;
  /** In the engine's axes. */
  readonly ear: NedVector;
  /** How fast the flight goes: 1 is as fast as the clock, and 0 stands. */
  readonly rate: number;
}

/** Everything heard at one moment. Slow motion is as much lower, and a flight that stands is silent. */
export function momentOf(carriers: readonly Carrier[], gain: number, hearing: Hearing): Moment {
  return {
    rotors: carriers.map((carrier, index) => heard(carrier, hearing, index)),
    gain: hearing.rate > 0 ? gain : 0,
  };
}
