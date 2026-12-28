# Expected pictures

CI compares the viewer with pictures of how it should look, in `viewer/tests/pictures/expected/`. A
change that shows fails until someone accepts it, and the pull request then shows the old and the new
picture side by side.

## What is compared

| Pictures | Size |
|---|---|
| Each airframe, camera, lens and time of day, a rolling shutter, the [overlays](overlays.md), obstacles, a slung load, a slope and a wreck, at fixed moments of the example scenarios | the scene, 640×360 |
| The list of overlays, for a quadrotor and for an aircraft with wings, and the setup of a pilot's input | the page, 1366×768 |
| The page in four states | the page, at 1366×768, 1920×1080 and 2560×1440 |

The four states are the ones that [ADR 0007](adr/0007-interface-standard.md) asks for:

| State | How the test gets there |
|---|---|
| Empty | the flight's first moment, before the plots have a line |
| Loading | the engine's download never arrives |
| Failed | the engine's download is refused |
| Stale | the physics worker stops answering just as the flight goes on |

Every picture is of a flight standing still, drawn with WebGL2 in the Chromium that Playwright pins, without a
graphics card. What the page measures of itself, such as the frame rate, is left out. The page brings
[its own fonts](viewer.md#fonts), so the text is the same on every computer, too.

## How much may differ

At most 25 pixels may differ by more than about 5 of 255 levels of brightness. That is only for
processors that round differently: one computer draws the same picture twice to the last bit, and two versions
of Chromium five apart drew all of them within the limit.

A test that never fails proves nothing, so three small changes must be refused every time: a flight 20 ms
further on, evening instead of afternoon, and the color of the labels 10 levels darker.

## Accepting a change

On Linux, with the engine [built](bindings.md):

```bash
cd viewer && npm run pictures:update
```

This is the only command that writes the pictures: a picture that is missing fails, too. It leaves alone what is
still within the limit. Look at the new ones before you commit them.

When CI refuses a picture, its run keeps the actual, the expected and the difference as the artifact
`pictures` for 14 days. A new version of three.js or Chromium can change every picture a little; that is a
change to look at and accept like any other.

## Smoke checks

Before the pictures, every file in `scenarios/` flies for 60 frames at the `low` level. An error in the console
or a request to another site fails, and so does a mean frame time over 300 ms. The limit is that high because CI
has no graphics card, so it only finds drawing that has become several times slower. It says nothing about the
frame rate on a real computer.
