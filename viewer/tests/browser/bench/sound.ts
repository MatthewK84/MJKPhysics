/** Has the browser's own audio thread fill a second of sound, for sound.spec.ts (#69). */
import { levelsOf } from '../../../src/sound/tones.ts';
import type { Moment } from '../../../src/sound/mix.ts';
import { rotorsIn } from '../../../src/sound/sound.ts';
import { spectrumOf, strongest } from '../../unit/spectrum.ts';
import type { SoundHeard } from './results.ts';

const RATE = 48_000;
const LENGTH = 2 ** 15;
const SPEED_RAD_S = 520;

async function run(): Promise<SoundHeard> {
  const context = new OfflineAudioContext(1, 2 * LENGTH, RATE);
  const node = await rotorsIn(context);
  const rotor = { radiusM: 0.127, blades: 2, speedRadS: SPEED_RAD_S, thrustN: 5, ahead: 0.5 };
  const moment: Moment = {
    rotors: [
      {
        shaftHz: SPEED_RAD_S / (2 * Math.PI),
        blades: rotor.blades,
        levels: levelsOf(rotor),
        distanceM: 2,
      },
    ],
    gain: 2,
  };
  node.port.postMessage(moment);
  const sound = (await context.startRendering()).getChannelData(0).subarray(LENGTH);
  const expectedHz = (rotor.blades * SPEED_RAD_S) / (2 * Math.PI);
  const { hz, peak } = strongest(spectrumOf(sound, RATE), 20, 2000);
  return { expectedHz, hz, peak };
}

const result = document.querySelector('#result');
run()
  .then((answer) => result?.replaceChildren(JSON.stringify(answer)))
  .catch((error: unknown) => result?.replaceChildren(JSON.stringify({ error: String(error) })));
