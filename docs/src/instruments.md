# Instruments and telemetry

The [viewer](viewer.md) shows a flight's numbers in two places: instruments over the scene, and plots of
the last ten seconds beside it. **Instruments** in the bar, or the key I, puts both away and brings them
back; `?instruments=off` at the end of the address begins without them. The [setup](pilot-input.md) takes
the plots' place while it is open.

Every number is the engine's own, from its [state](bindings.md#the-state) or its
[telemetry](bindings.md#the-telemetry). The page only changes the unit.

## Instruments

| Instrument | Shows |
|---|---|
| Attitude indicator | the horizon as it looks from the vehicle: banked right, it turns left; with the nose up, it sinks. A line every 10° of pitch, a number every 30° |
| Height | above the start's ground, in m |
| Mode | the mission, a replay, or the pilot's mode |
| Airspeed | speed through the air at the center of mass, in m/s, climb included. In [wind](scenarios.md#wind) it differs from the ground speed |
| Ground speed | speed over the ground, in m/s |
| Battery | the voltage at its terminals, and the current it gives |

## Plots

From the top: attitude, rates, motor speed, thrust, motor current and height. A dashed line is the target,
what the controller asks for; a solid line is what the vehicle does. The lines of the grid are 2 s apart.

- **The values** beside the names are those at the right end of the lines. Put the pointer on a plot, and
  all six show the values of that moment, with a line through it.
- **Rotors** are called by their place: FR is front right, RL is rear left.
- **A dash or a gap** means that the flight has no such number. In acro no attitude is asked for, and the
  Crazyflie's motor model has no current.
- **Going back** with the [slider](viewer.md#time-controls) moves the plots too: they end at the moment
  shown.
- **A spike is never lost.** A plot joins four rows, 32 ms, into one point, and draws from the least to the
  greatest of them.

A color means one thing. Roll, pitch and yaw have the same three colors in both plots that show them, and
each rotor has one color in its three plots. In either group, any two colors can be told apart with the
usual kinds of color blindness, and each name is written beside its color.

## What they cost

The panel's heading shows how much time the instruments and plots take of each picture, on average over
the last second. At most one plot is drawn in a picture, and each at most ten times a second.

The limit is 1 ms at 1920 × 1080. On the development container, a virtual machine with four processors
and no graphics card, 600 pictures of a flight took 0.6 ms each on average; about one in a hundred took
2 ms or more. That is the time of the page's own code. The browser then paints what changed, outside this
number.

A browser counts time in steps of about 0.1 ms, so only the average of many pictures says anything.

## What CI checks

| Property | Check |
|---|---|
| Instruments and plots take less than 1 ms of a picture at 1080p, on average | `viewer/tests/browser/instruments.spec.ts` times 600 pictures of a real flight in Chromium, without the scene: drawing that without a graphics card keeps every processor busy |
| The numbers fit each other | the same file: in a hover, the four motors' currents add up to the battery's |
| What a vehicle does not have is a dash | the same file, with the Crazyflie |
| Ranges, gaps, spikes and angles that wrap | `viewer/tests/unit/plots.test.ts` |
| Every field is the native one | [the browser bindings' comparison](bindings.md#what-ci-checks), at every tick |

## Limitations

- **The signals are fixed,** and a plot can't be saved. [`mjk trace`](cli.md#traces) writes every number
  of every tick.
- **On a slow computer** the plots are redrawn in turn, so at 5 pictures a second each is up to 1.2 s old.
