# Viewer

The viewer flies an example scenario in the browser, in real time, and draws it. It is the first
part of the renderer ([ADR 0004](adr/0004-renderer-stack.md)): a sunlit helipad and runway
([Daylight](daylight.md)), the scenario's own vehicle at its real size
([Airframe shapes](airframe-shapes.md)), and [five cameras](cameras.md) that watch it. You can take the flight over and fly it
[by hand](pilot-input.md), [instruments and plots](instruments.md) show its numbers, and [overlays](overlays.md) draw the forces on
it. Yellow bands mark the arms in front.

**[Open the live demo](demo/)**: this page, built from the newest version of the engine. It needs nothing
but a browser, and flies on your own computer. A phone can show it, but it is laid out for a screen at
least 1280 pixels wide.

To run it yourself, you need Node 22 or newer and the engine's [WebAssembly build](bindings.md):

```bash
cd viewer && npm ci && npm run build:wasm && npm run build && npm run preview
```

Then open the address it prints. The address chooses what to fly and how to draw it:

| Address ends in | Effect |
|---|---|
| nothing | flies `scenarios/square.toml` |
| `?scenario=hover` | flies `scenarios/hover.toml`; any file in `scenarios/` works, and `fixed-wing/x8-rectangle` for one in a folder there |
| `?seed=7` | flies with another [seed](scenarios.md) than the scenario's own: another turbulence, if it has any |
| `?light=17:30` | sets the [time of day](daylight.md#the-time-of-day): from `05:45` to `18:15`, or `noon`, `afternoon`, `evening` or `sunset` |
| `?fog=mist` | puts [fog](daylight.md#fog) on the ground: `none`, `mist` or `fog` |
| `?clouds=scattered` | puts [clouds](clouds.md) in the sky: `none`, `few`, `scattered` or `broken` |
| `?flight=opened` | flies the [saved flight](film.md) that was opened in this tab, and no scenario |
| `?at=12` | shows the flight standing still, 12 s after its start |
| `?camera=orbit` | begins with another [camera](cameras.md): `chase`, `orbit`, `fpv`, `observer`, `free` or `path` |
| `?tilt=25` | tilts the camera on the vehicle up by 25° |
| `?lens=fisheye` | gives the camera on the vehicle a [fisheye](cameras.md#the-fisheye) |
| `?shutter=2000` | opens the camera's shutter for 1/2000 s, at the same brightness ([Rotor appearance](rotor-appearance.md#two-other-cameras)) |
| `?aperture=2` | opens the camera's [lens](picture.md#depth-of-field) to f/2, at the same brightness: from 1 to 32 |
| `?focus=3` | focuses it 3 m away instead of on what flies |
| `?without=glare,motion` | leaves [effects](picture.md#leaving-effects-out) out: `shade`, `history`, `glare`, `motion`, `focus` or `fringes` |
| `?readout=16` | reads the picture from top to bottom over 16 ms, as a rolling shutter does |
| `?instruments=off` | begins without the [instruments and plots](instruments.md) |
| `?overlays=thrust,trails` | begins with these [overlays](overlays.md) on; `all` is every one |
| `?graphics=webgl2` | draws with WebGL2 even where the browser has WebGPU |
| `?quality=low` | draws with this [quality](quality.md), and not with the one that the page finds: `low`, `medium`, `high` or `ultra` |
| `?points=all` | draws every point of the page, also if that is [too slow](quality.md#what-the-page-finds-by-itself) |
| `?timing=on` | lists [what a picture takes](quality.md#what-a-picture-takes) |
| `?size=1920x1080` | draws a picture of this size and fits it into the page |

Join two with `&`. The scenario and airframe files are built into the page, so a changed file needs
`npm run build` again. `npm run dev` serves the page without that step.

## Choosing and sharing a flight

The strip above the scene has the menu of scenarios, by the aircraft that flies them, and the seed. Either
opens the page at another address, so the browser's Back button returns to the flight before.

**Copy link** copies the address of the scenario and its seed. Whoever opens it sees the same flight, to the
last bit: it ends with the same fingerprint, which is also the one of `mjk run <scenario> --seed <seed>`. What else
the address asks for, such as a camera, goes along. What a pilot did does not: save that flight as a
[run log](pilot-input.md).

A link names the scenario's file. If a later version of the engine changes the file or a model, the link shows the
flight as that version has it.

## The strip

The strip shows the frame rate and the longest wait between two frames, both over
the last second, and which graphics interface is in use. When the flight ends, it shows the
fingerprint, which must be the one `mjk run` prints for the same file.

If a running flight sends nothing for a second, the status reads *Stale* with the age of the last
update, because the picture is then that old. It clears when the flight is heard from again. A page that
was hidden or slow to draw is not a silent flight, so no frame counts for more than a quarter of a second.

## What is around a flight

What a scenario puts around its flight is drawn as the engine has it, so what looks like a touch is one:

- **Obstacles** are the shapes the solver uses: a building is a box, a pole a bar with round ends, a tree a
  trunk under a ball, and a net a sheet of threads in the middle of its box.
- **A slope** tilts the ground and the markers on it, and [uneven ground](scenarios.md#uneven-ground) has its own
  heights. Around a flight over level ground there are [hills](hills.md) in the distance.
- **A load** hangs on its rope, and the cameras stand back far enough for both. A load without a size is a ball
  of 5 cm radius. The engine only knows the ends of a slack rope, which pulls at nothing: the curve between them
  has the rope's length and stops at the ground.
- **Parts that come off** leave their place and are drawn where they fly and lie. A propeller that breaks off is
  drawn with solid blades. If the airframe has a [model of its own](airframe-shapes.md), the model keeps its
  battery.

![A quadrotor upside down on a concrete apron, with its battery and a propeller lying beside it](images/scenery-wreck.png)

![A quadrotor in the air with a box hanging from it on a rope](images/scenery-slung-load.png)

*The end of `x500-crash`, and `x500-slung-load` on its way.*

After a part comes off, the state's position is the center of mass of what is left. The viewer draws the vehicle
about the center of mass it had whole, which it finds from the [telemetry](bindings.md#the-telemetry).

## Time controls

The bar under the scene changes how the flight's time goes, never the flight:

| Control | Key | Effect |
|---|---|---|
| **Pause**, **Play** | Space | stands still, or goes on |
| **Step** | `.` | flies 1 ms more and stands still |
| **Step** with Shift | Shift and `.` | flies 20 ms, one reading of a pilot's sticks |
| **Speed** | | 0.1, 0.25, 0.5, 1, 2 or 4 times real time |
| the slider | arrow keys | goes to any moment that has been flown |

The brighter part of the slider's line has been flown. While you move the slider, the page shows the
rows it has kept, one for each 8 ms. When it rests, the engine flies to that very millisecond again from
the start, with the same commands, so you can go on from there. The 60 s square takes about a second to
fly again in full.

A mission goes on past the point it had reached. A flight you flew yourself stands still there until you
[take control](pilot-input.md#flying-a-part-again).

## From the engine to the screen

Physics and drawing keep their own time, so neither can delay or change the other:

1. **A worker flies.** Every 8 ms, `src/physics/live-flight.ts` takes the 1 ms steps the clock has made
   due, at the speed that is chosen. It copies the state and the telemetry after every eighth step and
   after the last, and hands the copies over: the buffer moves to the page without being copied again. The page shares no memory with the worker, because GitHub Pages can't send
   the headers that sharing needs.
2. **The page draws.** Before each repaint, `src/playback.ts` finds the moment to show, 8 ms ago,
   and blends the two rows around it. `src/time/history.ts` keeps every row, about 8 MB for a
   minute of flight. If the worker is late, the vehicle waits at the latest
   state; it is never drawn where it has not been.

Which steps are taken together depends on the clock, but the flight does not: the engine flies the
same ticks one at a time or thirty at once.

A flight that falls behind catches up at no more than 32 steps an update, or 128 at 4×. If it is more
than 250 ms behind, for example because the computer slept, it pauses and goes on from where it was. No step is
skipped, so the fingerprint is the same.

## Axes

The engine's axes point north, east and down; three.js's point east, up and south. `src/frames.ts`
converts positions and attitudes between them ([render frame](conventions.md#24-render-frame)), and
is the only file that does. Shapes given in body axes go through the same function.

Attitudes are blended linearly and scaled back to length 1. Over one update, 8 ms, that stays within
0.001° of a steady turn, even at 1000° a second.

## Fonts

The page brings its two fonts, so that it reads the same on every computer and without a network. Each is one
file with every weight, for Western European languages:

| Font | Used for | Size | License |
|---|---|---|---|
| [Inter](https://rsms.me/inter/) | the interface | 48 KB | SIL Open Font License 1.1 |
| [JetBrains Mono](https://www.jetbrains.com/lp/mono/) | numbers, plots and labels | 40 KB | SIL Open Font License 1.1 |

They come from the npm packages of [Fontsource](https://fontsource.org/), and the build puts their licenses in
`licenses/`. A flight waits for them, because the plots and labels are drawn once with the font there is; if one
does not arrive, the page uses the reader's own.

## What CI checks

| Property | Check |
|---|---|
| The flight on the screen is the native one | `viewer/tests/browser/viewer.spec.ts` watches the 20 s Crazyflie scenario in Chromium; it must end with the fingerprint of `mjk run` |
| Nothing is loaded from another site | the same test fails on any request that leaves the page's own address |
| A failure is shown, and can be retried | the engine's download is blocked, then allowed |
| Old news is called stale | the same file keeps the worker too busy to answer for a while; `viewer/tests/unit/silence.test.ts` has the limits |
| A shared link flies the same flight | the same file opens `?scenario=windy-hover&seed=7`, which must end with the fingerprint of `mjk run windy-hover.toml --seed 7`, and copies the link again |
| The live demo flies from its folder and downloads in under 2 s at 25 Mbit/s | `viewer/tests/demo/demo.spec.ts`, on the page that is published |
| A chosen moment stands still, and a wrong address is refused | `?at=` and `?light=` in the same file |
| Light and shadows | `viewer/tests/browser/light.spec.ts` measures them in the picture ([Daylight](daylight.md#what-was-measured)) |
| Propellers look as their speed and the shutter have it | see [Rotor appearance](rotor-appearance.md#what-ci-checks) |
| The vehicle is the one the file describes | see [Airframe shapes](airframe-shapes.md#what-ci-checks) |
| Cameras change over without a jump, and change nothing about the flight | see [Cameras](cameras.md#what-ci-checks) |
| A flight flown by hand replays to the same fingerprint | see [Pilot input](pilot-input.md#what-ci-checks) |
| Time controls change nothing about the flight | `viewer/tests/browser/time.spec.ts` pauses, steps, slows, speeds up and turns back a flight, which must end with the fingerprint of `mjk run` |
| Instruments and plots show the engine's numbers, in less than 1 ms of a picture | see [Instruments and telemetry](instruments.md#what-ci-checks) |
| Overlays show the engine's forces, in less than 1 ms of a picture | see [Debug overlays](overlays.md#what-ci-checks) |
| The sound's pitch is that of the blades | see [Sound](sound.md#what-ci-checks) |
| A saved flight ends as it did, a camera path goes through its keys, and a film has every picture | see [Saved flights and film](film.md#what-ci-checks) |
| The page brings its fonts, and flies without them if it must | `viewer/tests/browser/viewer.spec.ts` |
| Obstacles, loads and lost parts are drawn where the engine has them | `viewer/tests/unit/scenery.test.ts`, `loose.test.ts` and `viewer/tests/engine.test.ts` |
| The viewer looks as it did | see [Expected pictures](pictures.md) |
| Axes are converted correctly | `viewer/tests/unit/frames.test.ts`: each axis, roll, pitch and yaw, and 200 attitudes for which turning then converting must equal converting then turning |
| Blending and pacing | `viewer/tests/unit/playback.test.ts`, `history.test.ts` and `timing.test.ts` |
| WebGPU and WebGL2 draw the same picture | see [Drawing quality](quality.md#what-ci-checks) |

CI's machines have no graphics card, so it can't show that drawing keeps up with a 60 Hz display. The
[benchmark](quality.md#the-benchmark) does, on a computer with one.
