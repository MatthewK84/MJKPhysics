# Navigation sensors

- **Issue:** [#73](https://github.com/MatthewK84/MJKPhysics/issues/73)
- **Code:** `mjk_sensors::gnss::{Gnss, Home}`, `mjk_sensors::air::{Barometer, Airspeed}`,
  `mjk_sensors::gauge`, `mjk_sensors::magnetic::{Magnetometer, field_t}`,
  `mjk_sensors::rangefinder`, `mjk_sim::flight::sensing`
- **Equation prefix:** `SNS`

## Summary

Five sensors beside the [accelerometer and gyro](inertial-sensors.md):

- A satellite navigation receiver, whose fixes come out late, with a position error that changes
  slowly, a velocity error that does not remember, and dropouts. Its fixes are in WGS-84 latitude,
  longitude and altitude, and in meters from the origin.
- A barometer, which reads the standard atmosphere's pressure and feels the wind of flight and the
  rotors' downwash at its opening.
- An airspeed sensor, a pitot tube along the nose.
- A magnetometer in the earth's field, which is the World Magnetic Model of 2025 to 2030. The aircraft's
  iron bends that field and adds to it, and so does the battery's current.
- A rangefinder that looks along the body's down axis, and finds the ground and the
  [obstacles](../scenarios.md#obstacles).

Each runs in a [scenario](../scenarios.md) with `sensors = true` if the airframe's
[`[sensors]` table](../configuration.md#what-it-senses) has it. None changes a flight.

## Assumptions

1. **The world is flat, and laid on the ellipsoid at its origin.** Eq. (SNS-2) is good to a
   meter or so within 3 km of the origin, and drifts from the earth's true shape with the square of
   the distance.
2. **Mean sea level and the ellipsoid are one.** In truth they are up to about 100 m apart. The
   altitude is that above mean sea level.
3. **The errors along the three axes are unrelated**, and the receiver's grow no worse near the
   ground or in a turn.
4. **The latency is constant.**
5. **The barometer is at sea level's weather.** Its pressure is that of the standard atmosphere at the
   altitude of `[home]` and the height above it. The flight itself is in the same air wherever
   `[home]` is, which is that at sea level.
6. **A sensor's opening feels a fixed share of the dynamic pressure**, whatever the direction of the
   flow.
7. **The rotors' downwash goes with the square of their speed**, as in hover. An aircraft whose
   propellers have no blades to tell it by has none.
8. **A pitot tube reads the airspeed along the nose**, and nothing in backward flight. Real tubes keep
   the full pressure up to about 15° of flow angle, so this one reads a little less in a slip.

9. **The earth's field is the same over the whole flight**: that at `[home]` in its `year`. It changes by
   about 7 nT in a kilometer and by 23 nT in a kilometer of height, less than such a sensor's steps. The
   magnetized rocks of a place, which the model leaves out, change it more, by some 100 nT.
10. **The iron and the wires keep their field**, and the wires' goes with the battery's whole current,
    wherever it flows. The motors' own magnets are left out. A motor of the lag tier tells no current, so
    an aircraft with those feels none.
11. **A rangefinder's beam is a line**, and any surface sends it back. The load on a rope, what broke
    off and the aircraft itself are not in its way. Without a `[ground]` in the scenario there is nothing
    to find but obstacles.

## Equations

### Satellite navigation

Each axis of the position error $`e`$ is a first-order Gauss–Markov process with the standard
deviation $`\sigma`$ and the correlation time $`\tau`$, stepped exactly from one fix to the next,
$`\Delta t`$ later. The velocity error is white, with the standard deviation $`\sigma_v`$:

```math
e_{k+1} = e^{-\Delta t/\tau}\,e_k + \sigma\sqrt{1 - e^{-2\Delta t/\tau}}\;w_k
\qquad
\tilde{\mathbf{p}}_k = \mathbf{p}_k + \mathbf{e}_k
\qquad
\tilde{\mathbf{v}}_k = \mathbf{v}_k + \sigma_v\,\mathbf{w}_{v,k}
\qquad\text{(SNS-1)}
```

The first error is drawn with the same standard deviation, so the statistics hold from the start. A
fix comes out its latency after the moment $`t_k`$ that it is for, and carries that moment.

A place $`(n, e, d)`$ in meters from the origin at latitude $`\varphi_0`$, longitude $`\lambda_0`$ and
altitude $`h_0`$ is

```math
\varphi = \varphi_0 + \frac{n}{M + h_0}
\qquad
\lambda = \lambda_0 + \frac{e}{(N + h_0)\cos\varphi_0}
\qquad
h = h_0 - d
\qquad\text{(SNS-2)}
```

with the ellipsoid's radii of curvature along the meridian and across it, from its semi-major axis
$`a`$ and its eccentricity $`\varepsilon`$:

```math
N = \frac{a}{\sqrt{1 - \varepsilon^2\sin^2\varphi_0}}
\qquad
M = \frac{a\,(1 - \varepsilon^2)}{\left(1 - \varepsilon^2\sin^2\varphi_0\right)^{3/2}}
\qquad\text{(SNS-3)}
```

Dropouts begin and end at random between fixes. With a mean length $`T_d`$ and a share $`s`$ of the
time, the chances at each fix are

```math
P_\text{end} = \frac{\Delta t}{T_d}
\qquad
P_\text{begin} = P_\text{end}\,\frac{s}{1 - s}
\qquad\text{(SNS-4)}
```

While it lasts, the receiver says that it is lost and keeps its last fix.

### A sensor of one number

The barometer and the airspeed sensor read a pressure $`x`$ at a rate of their own, with a scale error
$`s`$ and a bias $`b_0`$ drawn at the start, a bias $`b_k`$ that walks, and noise of the standard
deviation $`\sigma`$. The reading is then rounded to a whole number of steps:

```math
y_k = (1 + s)\,x_k + b_0 + b_k + \sigma\,w_k
\qquad
b_{k+1} = b_k + K\sqrt{\Delta t}\;u_k
\qquad\text{(SNS-5)}
```

### Barometer

```math
x = p_\text{ISA}(h) + C_V\,\tfrac{1}{2}\rho V^2 + C_w\,q_i
\qquad\text{(SNS-6)}
```

$`p_\text{ISA}`$ is the [standard atmosphere's](atmosphere.md) pressure, $`V`$ the airspeed and
$`q_i`$ the dynamic pressure of the flow through the rotors. Momentum theory's induced velocity in
hover, $`v_i^2 = T/(2\rho A)`$, makes that a quarter of the disk loading, averaged over the $`R`$ rotors:

```math
q_i = \tfrac{1}{2}\rho v_i^2 = \frac{T}{4A}
\qquad
q_i = \frac{1}{R}\sum_{j} \frac{T_h}{4A_j}\left(\frac{\Omega_j}{\Omega_{h,j}}\right)^2
\qquad\text{(SNS-7)}
```

with the thrust $`T_h`$ and the speed $`\Omega_{h,j}`$ of each rotor in hover.

### Airspeed

The tube compares the pressure of the air it stops with that at rest, whose opening is off by the share
$`\kappa`$ of the dynamic pressure. $`u`$ is the airspeed along the nose:

```math
x = (1 + \kappa)\,\tfrac{1}{2}\rho\,\max(u, 0)^2
\qquad\text{(SNS-8)}
```

The indicated airspeed is what that pressure means at sea level's density
$`\rho_0 = 1.225`$ kg/m³. Above sea level it falls short of the true airspeed, as a real one does:

```math
V_\text{IAS} = \sqrt{\frac{2\max(y, 0)}{\rho_0}}
\qquad\text{(SNS-9)}
```

### The earth's magnetic field

The World Magnetic Model [5] is a sum of spherical harmonics up to degree 12 around the earth's center. With the
$`N`$ of Eq. (SNS-3), a place's geocentric latitude $`\varphi'`$ and distance $`r`$ from the center follow from

```math
r\cos\varphi' = (N + h)\cos\varphi
\qquad
r\sin\varphi' = \left(N(1 - \varepsilon^2) + h\right)\sin\varphi
\qquad\text{(SNS-10)}
```

The model's 180 coefficients change linearly over its five years, from $`t_0 = 2025`$:

```math
g_n^m(t) = g_n^m + (t - t_0)\,\dot g_n^m
\qquad
h_n^m(t) = h_n^m + (t - t_0)\,\dot h_n^m
\qquad\text{(SNS-11)}
```

With the reference radius $`a_m = 6371.2`$ km, the field north, east and down along the axes of a sphere is

```math
\begin{aligned}
X' &= -\sum_{n=1}^{12}\left(\frac{a_m}{r}\right)^{n+2}\sum_{m=0}^{n}
      \left(g_n^m\cos m\lambda + h_n^m\sin m\lambda\right)\frac{dP_n^m}{d\varphi'} \\
Y' &= \frac{1}{\cos\varphi'}\sum_{n=1}^{12}\left(\frac{a_m}{r}\right)^{n+2}\sum_{m=0}^{n}
      m\left(g_n^m\sin m\lambda - h_n^m\cos m\lambda\right)P_n^m \\
Z' &= -\sum_{n=1}^{12}(n+1)\left(\frac{a_m}{r}\right)^{n+2}\sum_{m=0}^{n}
      \left(g_n^m\cos m\lambda + h_n^m\sin m\lambda\right)P_n^m
\end{aligned}
\qquad\text{(SNS-12)}
```

$`P_n^m`$ are the Schmidt semi-normalized associated Legendre functions of $`s = \sin\varphi'`$, found from
$`P_0^0 = 1`$ and $`P_1^1 = \cos\varphi'`$ along the orders and then up the degrees:

```math
\begin{aligned}
P_m^m &= \sqrt{\frac{2m-1}{2m}}\,\cos\varphi'\,P_{m-1}^{m-1} \\
P_{n+1}^m &= \frac{(2n+1)\,s\,P_n^m - \sqrt{n^2 - m^2}\,P_{n-1}^m}{\sqrt{(n+1)^2 - m^2}} \\
\frac{dP_n^m}{d\varphi'} &= \frac{\sqrt{n^2 - m^2}\,P_{n-1}^m - n\,s\,P_n^m}{\cos\varphi'}
\end{aligned}
\qquad\text{(SNS-13)}
```

The ellipsoid's north and down are turned a little from the sphere's:

```math
\begin{aligned}
X &= X'\cos(\varphi' - \varphi) - Z'\sin(\varphi' - \varphi) \\
Y &= Y' \\
Z &= X'\sin(\varphi' - \varphi) + Z'\cos(\varphi' - \varphi)
\end{aligned}
\qquad\text{(SNS-14)}
```

### Magnetometer

The earth's field $`\mathbf B_w`$ is turned into the body's axes, bent by the symmetric matrix $`\mathbf S`$ of
the soft iron, and added to by the hard iron $`\mathbf b_0`$ and by the battery's current $`I`$. Bias and noise
walk and change as in Eq. (SNS-5), for each axis on its own:

```math
\mathbf y_k = (\mathbf I + \mathbf S)\,\mathbf R^\mathsf{T}\mathbf B_w + \mathbf b_0 + \mathbf b_k
  + \mathbf c\,I + \sigma\,\mathbf w_k
\qquad\text{(SNS-15)}
```

The reading is rounded to the sensor's steps, and ends at its range.

### Rangefinder

From its place $`\mathbf p + \mathbf R\,\mathbf r`$ the beam runs along the body's down axis. $`d`$ is how far it
gets before the [first surface](collision.md#rays):

```math
x = \min\left\{ d \ge 0 \;:\; \mathbf p + \mathbf R\left(\mathbf r + d\,\mathbf e_z\right)
  \text{ lies in the ground or an obstacle} \right\}
\qquad\text{(SNS-16)}
```

The reading has the errors of Eq. (SNS-5). There is none where $`x`$ is beyond the longest range or the
reading outside the two limits. The vehicle's lean makes the way longer, as it does for a real one.

## Validity range

| Quantity | Range | Why |
|---|---|---|
| Latitude of `[home]` | −89° to 89° | Eq. (SNS-2) divides by its cosine |
| Altitude of `[home]` | −1000 to 10,000 m | The barometer's atmosphere ends at 20 km; above, it keeps its reading |
| Fixes a second | up to 50 | |
| Latency | up to 2 s | |
| Share of dropouts | up to one half | |
| Year of `[home]` | 2025 to 2030 | The coefficients are fitted to those years |
| Airspeed | to about Mach 0.3 | Eq. (SNS-8) leaves out compression |

## Parameters

The [Holybro X500 V2](../airframes/holybro-x500-v2.md) has a receiver, a barometer and a compass:

| Parameter | Value | From |
|---|---|---|
| Position error north, and that east | 1.27 m | u-blox prints 1.5 m for half of the fixes [1], which is 1.177 standard deviations of a round normal distribution |
| Position error down | 2.5 m | Estimate: twice the horizontal one |
| Velocity error | 0.05 m/s | u-blox [1], for half of the time |
| Position error's memory, latency | 200 s, 100 ms | Estimates |
| Barometer's noise and steps | 1.2 Pa, 1 Pa | TE Connectivity [2], at its finest setting |
| Barometer's bias | 67 Pa, or 5.6 m | A third of its total error band of ±2.0 mbar from 0 to 50 °C [2] |
| Barometer's drift | 0.2 Pa in 1 s, 5 Pa in 10 minutes | Estimate |
| Share of the wind of flight and of the downwash | −0.1, −0.2 | Estimates; they depend on where the autopilot sits and what covers it |
| Compass's steps, range | 0.3 µT, 1600 µT | iSentek [6] |
| Compass's noise and drift | 0.2 µT, 5 nT in 1 s | Estimates |
| Hard iron, soft iron | 3 µT, 0.02 | Estimates, for a compass on a mast before it is calibrated |
| Field of the battery's wires | 0.1 µT for each ampere, down | Estimate: near full thrust a tenth of the earth's field |

## Implementation notes

- A `Gnss` keeps the fixes on their way in a queue that is as long as it ever needs to be from the
  start, so a step allocates nothing.
- The receiver's random numbers are drawn in dropouts too, so a dropout does not change the errors
  after it.
- `[home]` counts only for the receiver, the barometer and the compass. Without it the origin is where PX4's
  simulation starts, 47.397742° north and 8.545594° east, at sea level.

- The earth's field is worked out once, before the flight.
- The coefficients are the numbers of NOAA's file `WMM2025.COF`, which is in the public domain.

## Validation

`crates/mjk-sensors/tests/navigation.rs` and `magnetic.rs` hold each sensor against what it is configured to be:

| Test | Result |
|---|---|
| Position error over 4 hours of fixes | Size within 7 %, and 1/e of it left after one correlation time within 0.05 |
| Velocity error over the same | Size within 1 %, and none left at the next fix |
| Latency of 0, 1, 40, 250 and 2000 ms | Each fix comes out at that tick, for the state then |
| 200,000 fixes with dropouts | Share within 6 % and mean length within 6 % |
| Length of a degree at 0°, 45° and 60° | The published 110,574, 111,132 and 111,412 m of latitude, and 111,320, 78,847 and 55,800 m of longitude [3], within 1 m |
| Noise of 20,000 readings | Within 2 % |
| Bias, scale and drift of 4000 sensors | Within 5 % |
| Earth's field against 12 of NOAA's test values [7] | Within 0.0015 nT, as all 100 of them were in a check on the side |
| Compass's noise, and the iron of 4000 | Within 1 % and 2 % |
| Rangefinder's noise | Within 2 % |

Each fix and reading is the truth plus the errors of Eqs. (SNS-1) and (SNS-5), drawn from their named
streams.

`crates/mjk-sim/tests/navigation.rs` flies them: a fix is where the X500 was 120 ms before, the
barometer reads the standard atmosphere's pressure at its height, the downwash in hover is a quarter of
the disk loading within 1 %, and the Skywalker X8's pitot tube gives its airspeed in a crosswind of
9 m/s within 2 %. A flight is the same, bit for bit, with and without them.

`crates/mjk-sim/tests/compass.rs` holds the compass of a leaning X500 and of a turning Skywalker X8 against the
attitude, the field and the battery's current, and the rangefinder against a slope of 10° under a leaning X500,
a roof before the ground, and nothing at all.

## References

1. u-blox, *MAX-M10S data sheet*, UBX-20035208, R08.
2. TE Connectivity, *MS5611 Barometric Pressure Sensor*, data sheet, 06/2017.
3. National Imagery and Mapping Agency, *Department of Defense World Geodetic System 1984*, TR8350.2,
   third edition, 2000, for the ellipsoid; the lengths of a degree follow from it.
4. R. W. Beard and T. W. McLain, *Small Unmanned Aircraft: Theory and Practice*, Princeton University
   Press, 2012, chapter 7.
5. A. Chulliat et al., *The US/UK World Magnetic Model for 2025–2030*, technical report, National Centers
   for Environmental Information, NOAA, 2025.
6. iSentek, *IST8310 3D Magnetometer*, data sheet, version 1.2.
7. NOAA, `WMM2025_TestValues.txt`, in the [coefficient file's archive](https://www.ncei.noaa.gov/products/world-magnetic-model),
   December 2024.
