# Clouds

Fair-weather clouds drift in the sky, and their shadows over the ground
([#65](https://github.com/MatthewK84/MJKPhysics/issues/65)). The list behind the button **Picture** chooses how many
there are, and so does the address:

![Scattered clouds and their shadows on the hills](images/scenery-clouds.png)

| `?clouds=` | Of the sky they cover |
|---|---|
| `none` | nothing |
| `few` (default) | 1 to 2 eighths |
| `scattered` | 3 to 4 eighths |
| `broken` | 5 to 7 eighths |

The names and the eighths are those of weather reports. The level `low` of the [drawing quality](quality.md) has no
clouds and no shadows of them, whatever the address says.

> **The engine does not know the clouds.** They are only drawn. Wind and turbulence come from the
> [scenario](scenarios.md), and are the same under every sky.

## Their shape

The clouds lie between 1400 and 2500 m above the start. Each place there has a density that follows from noise, as in
A. Schneider's clouds:

1. Smooth noise says where clouds are. It is compared with a threshold for each name of the table above.
2. Billows, which are round cells joined by smooth noise, give them their shape. Every cloud is flat below and round
   above, and thicker ones are taller.
3. Smaller billows are cut out of their rims.

The graphics card works the noise out once, when the page starts. The field of clouds begins again after 19.2 km,
which haze and distance hide.

## Their light

Along each line of sight the light of the cloud adds up step by step, until less than 1% of what is behind comes
through. The densest part takes 4% of the light in a meter. Each step has three kinds of light:

- sunlight that drops turn once. Most goes on ahead, so rims before the sun shine;
- sunlight that drops turned many times, which makes thick clouds white. How strong it is, and that it fades
  with 12% of the power that direct sunlight does, is chosen by eye;
- the light of the sky from above, and of the ground from below.

The air before a cloud dims it and adds the color of the horizon, as for [distant ground](daylight.md#distance).

## Their shadows

Most of the light that drops turn aside still goes on ahead, so much more of it gets through a cloud than
$`e^{-\tau}`$. C. F. Bohren gives for a cloud that takes the power $`\tau`$ of e of a straight ray

```math
T = \frac{1}{1 + \tfrac{3}{4}\,(1 - g)\,\tau},
\qquad g = 0.85
\qquad\text{(CLOUD-1)}
```

The page adds up $`\tau`$ toward the sun for 512 by 512 places, one each 37.5 m, whenever the clouds or the sun
change. That is the share of sunlight that comes to the ground, the vehicle and the plants. A shadow lies where the
cloud is before the sun, not below the cloud. With the sun lower than 6°, shadows lie as if it stood at 6°.

## Their way

The clouds move with the scenario's steady wind. Friction slows the wind near the ground, so they go twice as fast as
the wind 2 m up: 0.7 of the wind aloft is left at 10 m, and by the logarithmic law over grass 0.5 at 2 m. Gusts don't
move them.

## Drawing them quickly

Clouds are smooth, so they are drawn in a smaller picture than the rest:

| `?quality=` | One point for | Steps through the clouds | Uses the pictures before |
|---|---|---|---|
| `low` | no clouds | | |
| `medium` | 4 × 4 points | 32 | no |
| `high` | 3 × 3 points | 40 | yes |
| `ultra` | 2 × 2 points | 64 | yes |

Each picture begins its steps at another place. At `high` and `ultra` nine tenths of the picture before are kept, from
where the same part of the cloud was then, so that the steps can't be seen.

## What they leave out

- They are always behind everything else, so nothing can fly into or above them. The examples fly up to 220 m high,
  far below them.
- They don't change the light of the sky on the ground, which under `broken` clouds is too blue and too dark.
- They keep their shape while they drift.

## How it is checked

`viewer/tests/browser/clouds.spec.ts` draws clouds in Chromium and reads the numbers:

| Property | Limit | Measured |
|---|---|---|
| Share of the sky that `few`, `scattered` and `broken` cover, straight up | as in the table above | 1.4, 3.6 and 6.4 eighths |
| Places on the ground whose shadow says the same as the cloud before the sun, with the sun at 35° | over 99% | 99.8% |
| Thick clouds from below, against a white sheet in the sun: darkest and brightest | 0.1 to 0.3 and 0.5 to 1 | 0.20 and 0.58 |
| Clouds after the wind carried them, against the same seen from as far upwind | the same within 0.001 | the same |
| Sky that shows through at `medium`, `high` and `ultra`, against 240 steps at full size, on average | within 4%, and less from level to level | 2.6%, 1.0% and 0.8% |

How fast clouds are drawn depends on the graphics card, and CI has none. `?timing=on` shows it.

## References

- A. Schneider, "The real-time volumetric cloudscapes of Horizon Zero Dawn", *Advances in Real-Time Rendering in
  Games*, SIGGRAPH 2015: noise of smooth and round cells, and what is cut out of the rims.
- C. F. Bohren, "Multiple scattering of light and some of its observable consequences", *American Journal of Physics*
  55, 1987: Eq. (CLOUD-1).
- L. G. Henyey, J. L. Greenstein, "Diffuse radiation in the galaxy", *Astrophysical Journal* 93, 1941: how drops turn
  light.
- J. Jimenez, "Next generation post processing in Call of Duty: Advanced Warfare", SIGGRAPH 2014: the noise that
  begins the steps.
