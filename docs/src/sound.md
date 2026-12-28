# Sound

The button **Sound** in the bar of the [viewer](viewer.md), or the key N, lets you hear the aircraft
([#69](https://github.com/MatthewK84/MJKPhysics/issues/69)). It is off at first, because browsers let a page make a sound only once
somebody has clicked on it.

Nothing is recorded. Every rotor is a voice of its own, which the page works out from the speed and the thrust that the
engine gives it, so a hover with four slightly different speeds beats as a real one does, and a climb is heard before it
is seen.

## What a rotor sends

A rotor with $`B`$ blades that turns at $`\Omega`$ pushes the air $`B`$ times in a turn. Its tones are at

```math
f_m = \frac{m B \Omega}{2\pi}, \qquad m = 1, 2, \dots, 8
\qquad\text{(SOUND-1)}
```

- **The steady load.** Even blades with an even load are heard, because the load goes around. L. Gutin worked out how loud
  that is at the distance $`r`$ and the angle $`\theta`$ from the way of the thrust $`T`$ (*On the Sound Field of a Rotating
  Propeller*, NACA TM 1195, 1948), with all of the load at $`R_e = 0.8 R`$. The peak of tone $`m`$ is

  ```math
  p_m = \frac{m B \Omega}{2\pi c\, r}
  \left(\frac{c\,Q}{\Omega R_e^2} - T \cos\theta\right)
  J_{mB}\!\left(\frac{m B \Omega R_e}{c} \sin\theta\right)
  \qquad\text{(SOUND-2)}
  ```

  where $`Q`$ is the torque. The engine does not say it, so it is that of a hover, $`Q = T v_h / (0.6\,\Omega)`$, with $`v_h`$ from
  [momentum theory](plants.md#air-from-the-rotors) and 60% of the power moving air.
- **The uneven load.** The blades of a small aircraft fly through the air over its arms and through each other's wakes,
  and their load jumps each time. A force that comes and goes with the peak $`F_m`$ and is much smaller than its
  waves is heard as

  ```math
  p_m = \frac{f_m F_m}{2 c\, r} \left|\cos\theta\right|, \qquad F_m = \frac{0.05\,T}{m^2}
  \qquad\text{(SOUND-3)}
  ```

- **The hiss** of the eddies that the blades leave: noise around $`7\Omega`$ (in hertz, for $`\Omega`$ in radians per second,
  up to 8 kHz), that swells as each blade passes.
- **The motor.** A motor with 14 magnets has 7 pairs of poles, so its field turns seven times as fast as the shaft, and
  it is switched six times in each of those turns. Both are heard. Propellers with a radius below 5 cm have none of it:
  such small ones sit on motors with brushes.

## What the ear hears

You hear what the camera would. Each rotor's sound goes into a line as long as the air is deep, and what arrives now is
what was sent

```math
\tau = \frac{r_\tau}{c}, \qquad c = 340.3\ \text{m/s}
\qquad\text{(SOUND-4)}
```

ago. An aircraft that comes closer with $`\dot r < 0`$ was farther off then. For the distance $`r`$ now it was at

```math
r_\tau = \frac{r}{1 + \dot r / c}
\qquad\text{(SOUND-5)}
```

So sound comes late, falls with the distance, and rises and drops in pitch as an aircraft flies past the **Observer**. That is
the Doppler shift, and nothing else in the code makes it. Another camera is another place, and the sound changes over in
10 ms without a whistle.

- **Slow motion is as much lower,** as when a tape runs slowly, and a flight that stands is silent.
- **The loudness is chosen for each aircraft,** so that one of its weight is as loud from three times its width away,
  whatever its size. A real Crazyflie is far softer than a real X500; here you hear both. Within one flight the
  levels keep to each other.

## What CI checks

| Property | Check |
|---|---|
| The tones are where the simulated speeds put them | `viewer/tests/sound.test.ts` flies the X500, the Crazyflie and the Aerosonde, and finds the first three tones in a Fourier transform of what is heard, within 1% |
| Four rotors with four speeds are heard as four | `viewer/tests/unit/sound.test.ts`, each within 0.1 Hz |
| The Doppler shift of an aircraft at 40 m/s, both ways | the same file, within 0.2 Hz of 239 Hz |
| Loudness falls with the distance, and follows Eq. (SOUND-2) | the same file, within 2% |
| Sound comes late, and another camera is no whistle | the same file |
| The browser's audio thread plays the same | `viewer/tests/browser/sound.spec.ts` |

## Limitations

- **How loud the uneven load, the hiss and the motor are is a guess,** and not measured. No airframe file here says
  how loud its aircraft is. The pitches are the simulation's; the timbre is not evidence of anything.
- **Every motor has 7 pairs of poles.** The airframe files do not say how many there are.
- **The ground does not reflect,** hills do not hide, the air does not swallow high tones, and the wind makes no
  sound of its own.
- **Four voices take about a tenth of one processor's time** on the development container, on the browser's audio thread, and
  nothing while the sound is off.
