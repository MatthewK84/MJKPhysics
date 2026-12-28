# Pilot input

Any quadrotor's flight in the [viewer](viewer.md) can be taken over and flown by hand, from the keyboard, a gamepad
or a radio transmitter on a USB cable. What you fly is recorded, and flies again to the same final
fingerprint.

1. Choose the input in the bar under the strip. A gamepad or radio appears there after you press a
   button or move a stick on it, because browsers hide it until then.
2. Press **Take control**. The vehicle stops and holds its place, in position mode.
3. Fly. The flight ends when you press **End flight**, at the scenario's end, or where the vehicle comes
   down to height 0; the bar then shows how fast it was.
4. **Replay** flies it again from the start. Any camera can watch. **Save flight** downloads it as a
   [run log](cli.md#run-logs), which the page [opens again](film.md) and the command line flies again and checks:

```bash
mjk replay hover-flight.json
```

## Flying a part again

Move the slider under the scene back, and the flight stands still at that moment
([Time controls](viewer.md#time-controls)). **Play** shows what you flew. **Take control** gives you the
sticks there instead: what you had flown after that moment is dropped, and **Save flight** then saves the
new flight. Save the old one first if you want to keep it.

## Sticks

| | Keyboard | Gamepad | Radio |
|---|---|---|---|
| Throttle | W up, S down | left stick, up and down | axis 3 |
| Yaw | D right, A left | left stick, left and right | axis 4 |
| Pitch | up arrow: nose down; down arrow: nose up | right stick, up and down | axis 2 |
| Roll | right and left arrows | right stick, left and right | axis 1 |
| Next mode | M | the top one of the four buttons on the right | M on the keyboard, or a switch you choose |

A held key moves its stick to the end in a third of a second, and a released one brings it back twice as
fast. With the free camera, W A S D move the camera and only the arrows fly.

A radio must be in its USB joystick mode. In EdgeTX's *Classic* joystick, channels 1 to 8 are the axes 1
to 8 and channels 9 to 32 are the buttons 1 to 24
([EdgeTX manual](https://manual.edgetx.org/color-radios/model-settings/model-setup/usb-joystick)). The
viewer begins with the channel order aileron, elevator, throttle, rudder. The manual does not say which
way the elevator counts; the viewer takes forward as positive. Look at the setup before the first
flight: pulling the stick back must move the pitch mark to the right. If it goes left, change
*Reversed*.

A radio's throttle stays where it is put. Its middle is hover, or holds the height, so put it there
before you take control.

## Modes

| Mode | Roll and pitch | Yaw | Throttle | Released |
|---|---|---|---|---|
| Position | speed over the ground | turn rate | climb rate | stops and holds its place |
| Altitude | tilt | turn rate | climb rate | levels, holds its height, drifts |
| Angle | tilt | turn rate | thrust | levels, drifts |
| Acro | turn rate | turn rate | thrust | keeps the tilt it has |

A full stick is the airframe's own limit, except in acro, where you set the rates.
[A pilot at the sticks](models/flight-control.md#a-pilot-at-the-sticks) has the details.

## Setup

**Setup** opens a panel for the chosen input. It works before, during and after a flight, and shows where
every stick is. The browser keeps the settings for each device by itself.

![The setup panel for a radio, beside a flight that has ended](images/pilot-setup.png)

- **Axis and reversed.** Which of the device's axes moves the stick, and whether it runs the other way.
- **Travel.** *Calibrate* learns where each axis rests and how far it goes, with $`r_0`$ the rest and
  $`r_-`$ and $`r_+`$ the ends. The two sides are scaled by themselves, and $`x`$ is kept from −1 to 1:

```math
x = \begin{cases}
(r - r_0)/(r_0 - r_-) & r < r_0\\
(r - r_0)/(r_+ - r_0) & r \ge r_0
\end{cases}
\qquad\text{(PIL-1)}
```

- **Deadband and expo.** The deadband $`d`$ is the share of the travel around the middle that counts as
  released. Expo $`e`$ makes the middle gentler. Neither changes the ends:

```math
s = \frac{\max(|x| - d,\ 0)}{1 - d},\qquad
y = \operatorname{sgn}(x)\,\bigl((1 - e)\,s + e\,s^3\bigr)
\qquad\text{(PIL-2)}
```

- **Acro rates.** The body rate at full stick, to 2000°/s: 200°/s in roll and pitch and 100°/s in yaw to
  begin with.
- **Mode.** A button that goes to the next mode, or an axis read as a switch with a mode for each of its
  three positions. M still works; the switch counts again when it moves.

A gamepad begins with a deadband of 8% and an expo of 30%. A radio begins with 2% and none, since it
shapes its sticks itself.

## When the input is lost

If the device disconnects, the viewer asks for position mode with every stick released: the vehicle stops
and holds its place, and the bar says so. The sticks fly again when the device is back. The same happens
while the page is hidden, because a hidden page draws nothing and so reads no sticks. That is recorded
like any other command.

## From the stick to the engine

The page reads the input before each picture and sends a command when something has changed. The physics
worker gives it to the engine, which reads its commands every 20 ms
([Browser bindings](bindings.md#flying-by-hand)) and records what it has read, not what the device sent.
So the record needs no device and no settings, and *when* the page ran makes no difference to a replay.

## What CI checks

CI has no gamepad or radio. The tests put simulated ones in the browser's Gamepad API.

| Property | Check |
|---|---|
| A flight flown by hand replays to the same fingerprint | `viewer/tests/browser/pilot.spec.ts` flies from the keyboard through all four modes in Chromium, then replays in the page and with `mjk replay` |
| A gamepad flies, changes modes, and holds the place when it is gone | the same file; the commands are read from the saved flight |
| A radio is calibrated, given a switch, and known again after the page is loaded anew | the same file |
| Letters move the free camera and not the vehicle | the same file |
| Calibration, deadband, expo, modes, kept settings | `viewer/tests/unit/pilot.test.ts`; settings that make no sense give way to the usual ones |
| A flight taken over from an earlier moment replays to its own fingerprint | `viewer/tests/browser/time.spec.ts`, in the page and with `mjk replay`; `viewer/tests/time.test.ts` compares it with one that was never turned back |
| Commands are given again at their own ticks | `viewer/tests/unit/live-flight.test.ts`, from six moments of one flight |

## Limitations

- **No real radio or gamepad has been tried yet.** The channel order and the elevator's direction are
  assumptions; if yours differ, change them in the setup.
- **No ground in the viewer's scenarios yet,** so a flight ends at height 0, and there is no arming. The engine
  has a [ground](scenarios.md#ground) for scenarios that ask for it.
- **A flight is as long as its scenario,** 60 s for the square.
- **No trims, force feedback or touch controls,** and a saved flight can't be opened in the viewer.
- **An aircraft with wings can't be flown by hand here yet.** On a
  [route](scenarios.md#routes-for-fixed-wing-aircraft) the bar says so, and has no **Take control**.
- **Only the cascaded controller has a pilot's modes.**
