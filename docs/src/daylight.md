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
| `noon` | 60° | south | f/16, 1/125 s, ISO 100 | 100.1 klx | 17.4 klx |
| `afternoon` (default) | 35° | southwest | f/11, 1/125 s, ISO 100 | 86.5 klx | 11.5 klx |
| `evening` | 10° | 250° from north | f/5.6, 1/125 s, ISO 100 | 33.8 klx | 3.5 klx |

The exposure stays as set, whatever is in view.

## Sun and sky

The numbers are those of the "very clear" sky, type V.4 of the fifteen standard skies of Kittler,
Perez and Darula. Sunlight crosses this much air, relative to a sun overhead, when the sun is
$`\gamma`$ degrees high (Kasten and Young):

```math
m = \frac{1}{\sin\gamma + 0.50572\,(\gamma + 6.07995)^{-1.6364}}
\qquad\text{(LIGHT-1)}
```

The illuminance on a surface facing the sun is what is left of the 133.8 klx above the atmosphere.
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

The formulas hold for a sun from 1° to 90° high; the code refuses others.

## The sky's picture

three.js draws the sky with the model of Preetham, Shirley and Smits. Its brightness has no unit, so
`viewer/src/light/sky-model.ts` adds up its light over the whole sky and scales it to equation
(LIGHT-3). A picture of that sky, above sunlit concrete, then lights everything in the scene.

The model's blue is far too strong for a light: its average is that of daylight of tens of thousands
of kelvin. Measured skylight under a clear sky is mostly between 8,000 and 10,500 K (Hernández-Andrés
and others, Table 1). For the light it casts, the sky's color is therefore weakened until its average
has the blue of daylight of 10,000 K. The sky one looks at keeps the model's color, because with the
weaker one it looks overcast. So the sky on the screen is bluer than the light that falls from it.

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

The AgX curve then fits the picture into what a screen can show. Bright things fade toward white
instead of being cut off.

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

Haze is that of a day on which one sees 10 km.

## What was measured

`viewer/tests/browser/light.spec.ts` draws the scene in Chromium and measures the picture. The numbers
are from the software renderer that CI also uses.

| Property | Limit | Measured |
|---|---|---|
| Sunlight on a level gray card, against (LIGHT-2), at all three times of day | within 5% | within 0.5% |
| Skylight on the same card, against (LIGHT-3) | within 5% | 3 to 4% too bright |
| Shadow of the [Crazyflie](airframe-shapes.md) 2 m up: darkest point | below 30% of the ground's brightness in the sun | 14% |
| its place, against its circuit board's | within 5 mm | within 2.9 mm |
| its width, 73 mm across the motors and 110 mm across the blade tips | 72 to 111 mm | 74 to 87 mm |
| its place over eight views from a drifting camera | within 2 mm | within 1.1 mm |

The tips are finer than the shadow map can show, so the shadow is narrower than the vehicle. A point of
that picture covers about 2.6 mm of the ground.

`viewer/tests/unit/light.test.ts` checks the formulas against values worked out by hand.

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
- J. Hernández-Andrés, J. Romero, J. L. Nieves, R. L. Lee, "Color and spectral analysis of daylight in
  southern Europe," *Journal of the Optical Society of America A* 18(6), 1325–1335, 2001: Table 1, the
  row of Ando and others for a clear north sky.
- A. J. Preetham, P. Shirley, B. Smits, "A practical analytic model for daylight," *SIGGRAPH 1999*,
  91–100.
- S. Lagarde, C. de Rousiers, "Moving Frostbite to Physically Based Rendering 3.0," *SIGGRAPH 2014*
  course notes; read here through the documentation of an open-source implementation, not directly.
