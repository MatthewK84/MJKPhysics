# Daylight

The [viewer](viewer.md) lights its scene in real units: illuminance in kilolux and luminance in
kilocandela per square meter, turned into a picture by a camera's aperture, shutter time and
sensitivity. This page gives the formulas, where they come from, and what was measured in the
finished picture.

![The square scenario at noon, 2.5 s after the start](images/daylight-noon.png)

![The same moment in the afternoon](images/daylight-afternoon.png)

![The same moment in the evening](images/daylight-evening.png)

A scenario has no date or place, so the time of day is one of three fixed settings:

| `?light=` | Sun's height | Sun's direction | Camera | Sun, facing it | Sky, on level ground |
|---|---|---|---|---|---|
| `noon` | 60° | south | f/13, 1/125 s, ISO 100 | 101.0 klx | 20.4 klx |
| `afternoon` (default) | 35° | southwest | f/10, 1/125 s, ISO 100 | 87.8 klx | 16.8 klx |
| `evening` | 10° | 250° from north | f/5, 1/125 s, ISO 100 | 36.0 klx | 7.4 klx |

The exposure stays as set, whatever is in view.

## Sun and sky

The light is worked out from what is in the air, as S. Hillaire describes. Sunlight of 133.8 klx, with
the color of a black body of 5772 K, comes in above 100 km of air over a round Earth. Three things are in
its way. A kilometer of each takes this much out of red, green and blue light, in thousandths:

| | Red | Green | Blue | Where |
|---|---|---|---|---|
| Air | 5.802 | 13.558 | 33.1 | 1/e of it at 8 km |
| Ozone, which only swallows light | 0.650 | 1.881 | 0.085 | densest at 25 km, none 15 km above and below |
| Haze, of which 92% goes on in other directions | 76 | 100 | 134 | 1/e of it at 1.2 km |

Air and ozone are Hillaire's. The haze is the viewer's own choice: enough that the sunlight is that of a
very clear day (below). What is left of light after a way through the air is

```math
T = \exp\!\left(-\int \left(\sigma_\text{air} + \sigma_\text{haze} + \sigma_\text{ozone}\right)\mathrm{d}s\right)
\qquad\text{(SKY-1)}
```

The sky's light in a direction is the sunlight that air and haze along that line turn toward the eye.
Air turns light nearly alike in all directions, haze mostly a little, which makes the bright glow around
the sun. For the angle $`\theta`$ and $`g = 0.8`$, the shares for each steradian are

```math
p_\text{air} = \frac{3}{16\pi}\left(1 + \cos^2\theta\right),
\qquad
p_\text{haze} = \frac{3}{8\pi}\,\frac{(1 - g^2)(1 + \cos^2\theta)}{(2 + g^2)(1 + g^2 - 2g\cos\theta)^{3/2}}
\qquad\text{(SKY-2)}
```

Much light is turned more than once. After two turns it comes from nearly everywhere alike, and each
further turn sends on the same share $`f`$ of the light before. With $`L_2`$ the light of the second
turn, all of them together give

```math
L_\text{more} = L_2\,(1 + f + f^2 + \dots) = \frac{L_2}{1 - f}
\qquad\text{(SKY-3)}
```

The page works all of this out once as it starts, in tables: sunlight and its later turns for every
height, then the sky for 64 × 48 directions. So WebGPU and WebGL2 draw the same sky. The sun's lamp has
the sunlight's strength and color, and a picture of the sky above sunlit concrete lights everything else.

The sky is that seen from the ground, also for a camera high up.

### Against the standard sky

The numbers are compared with those of the "very clear" sky, type V.4 of the fifteen standard skies of
Kittler, Perez and Darula. Sunlight crosses this much air, relative to a sun overhead, when the sun is
$`\gamma`$ degrees high (Kasten and Young):

```math
m = \frac{1}{\sin\gamma + 0.50572\,(\gamma + 6.07995)^{-1.6364}}
\qquad\text{(LIGHT-1)}
```

Clean air takes away the share $`a_v`$ for each unit of air mass, and the air of a very clear day
counts as $`T_v = 2.5`$ clean atmospheres:

```math
E_\text{sun} = 133.8\ \text{klx}\cdot e^{-a_v\,m\,T_v},
\qquad a_v = \frac{1}{9.9 + 0.043\,m}
\qquad\text{(LIGHT-2)}
```

The whole sky, without the sun, casts 0.15 of the light that level ground would get with no
atmosphere:

```math
E_\text{sky} = 0.15 \cdot 133.8\ \text{klx}\cdot\sin\gamma
\qquad\text{(LIGHT-3)}
```

| Sun's height | Sun, viewer | Sun, standard | Sky, viewer | Sky, standard |
|---|---|---|---|---|
| 60° | 101.0 klx | 100.1 klx | 20.4 klx | 17.4 klx |
| 35° | 87.8 klx | 86.5 klx | 16.8 klx | 11.5 klx |
| 10° | 36.0 klx | 33.8 klx | 7.4 klx | 3.5 klx |
| 5° | 12.6 klx | 11.1 klx | 4.0 klx | 1.7 klx |

The sunlight agrees. The viewer's sky is brighter, by a sixth with a high sun and by more than twice
with a low one. The standard's share of 0.15 is one number for all heights of the sun, and real air turns
a larger share of low sunlight, because the light crosses more of it.

## The camera

A camera's three settings make its exposure value, counted at ISO 100. Each step up needs twice the
light. $`N`$ is the f-number, $`t`$ the shutter time in seconds and $`S`$ the ISO sensitivity:

```math
\mathrm{EV}_{100} = \log_2\!\left(\frac{N^2}{t}\cdot\frac{100}{S}\right)
\qquad\text{(LIGHT-4)}
```

The luminance that fills the sensor follows from the ISO 12232 definition of sensitivity, as Lagarde
and de Rousiers apply it, with $`q = 0.65`$ the share of light a usual lens passes:

```math
L_\text{full} = \frac{78}{100\,q}\cdot 2^{\mathrm{EV}_{100}} \approx 1.2\cdot 2^{\mathrm{EV}_{100}}\ \text{cd/m}^2
\qquad\text{(LIGHT-5)}
```

Like a camera set for daylight, the picture shows light of 5500 K as white. Sunlight in the afternoon is
then nearly white, the sky is blue, and the light near sunset is orange.

The AgX curve then fits the picture into what a screen can show. Bright things fade toward white
instead of being cut off. AgX is flat by design, so the picture is given a tenth more color and a
power of 1.2 more contrast, both about mid-gray. `viewer/src/picture/film.ts` has the two numbers.

## Shadows

The sun's shadows come from three maps of 2048 × 2048 points. The first reaches 8 m from the
camera, the second 40 m and the third 300 m. The nearer a map ends, the finer its points, so a
followed vehicle and the ground just under it have the sharpest shadows. Each map moves in
steps of whole points, which keeps the edges still while the camera moves. That is the usual
[quality](quality.md); the other levels have fewer maps, or finer ones.

Real sunlight blurs a shadow's edge by about a hundredth of the distance to what casts it, because the
sun is half a degree wide. The viewer's edges don't widen with distance.

## The ground

The ground is generated in code: no pictures are downloaded. The apron's joints are 1 m apart, along
north and east through the start. The cones are 0.45 m tall and the post is 1.8 m, in 0.3 m bands. The
circle of the helipad has a radius of 3 m around the start, and the runway is 18 m wide, 40 m to the
east. None of it is part of the physics: a vehicle flies through a cone.

The ground ends 4 km away. It fades into the color of the horizon behind it, as on a day on which one sees
10 km. That is hazier than the air the sky is worked out from, and hides where the ground ends.

## What was measured

`viewer/tests/browser/light.spec.ts` draws the scene in Chromium and measures the picture. The numbers
are from the software renderer that CI also uses.

| Property | Limit | Measured |
|---|---|---|
| Sunlight on a level gray card, against what the page works out, at all three times of day | within 5% | within 0.8% |
| Skylight on the same card | within 5% | within 1.7% |
| Shadow of the [Crazyflie](airframe-shapes.md) 2 m up: darkest point | below 30% of the ground's brightness in the sun | 15% |
| its place, against its circuit board's, on the average of 24 places | within 2 mm | within 1.2 mm |
| its width, 73 mm across the motors and 110 mm across the blade tips | 72 to 111 mm | 73 to 79 mm |
| its place over eight views from a drifting camera | within 2 mm | within 0.8 mm |

The tips are finer than the shadow map can show, so the shadow is narrower than the vehicle. A point of
that picture covers about 2.6 mm of the ground. The points of the shadow map lie a centimeter apart on the
ground, whatever the vehicle does, so in any one place its shadow is up to 7 mm off.

`viewer/tests/unit/sky.test.ts` checks the sky against sums done by hand and the standard sky.

The pictures above are taken with one command, after [building the viewer's engine](bindings.md):

```bash
cd viewer && npm run screenshots
```

A repeat on the same computer gives the same files, bit for bit. Another computer's graphics can
differ slightly. No test compares the pictures yet; that comes with
[#42](https://github.com/MatthewK84/MJKPhysics/issues/42).

## References

- R. Kittler, R. Perez, S. Darula, *A set of standard skies characterizing daylight conditions for
  computer and energy conscious design*, final report of project US–SK 92 052, Slovak Academy of
  Sciences, Bratislava, 1998: the solar constant, eqs. (5) and (7), and Table 2, sky type V.4.
- F. Kasten, A. T. Young, "Revised optical air mass tables and approximation formula," *Applied
  Optics* 28(22), 4735–4738, 1989.
- S. Hillaire, "A scalable and production ready sky and atmosphere rendering technique," *Computer
  Graphics Forum* 39(4), 13–22, 2020.
- S. Lagarde, C. de Rousiers, "Moving Frostbite to Physically Based Rendering 3.0," *SIGGRAPH 2014*
  course notes; read here through the documentation of an open-source implementation, not directly.
