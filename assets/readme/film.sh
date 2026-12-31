#!/usr/bin/env bash
# Makes flight.webp, the film of the README (#84). It needs a built viewer (docs/src/viewer.md) and ffmpeg.
set -euo pipefail

root="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
film="$root/viewer/dist/film"
mkdir -p "$film"

# The first 4 s of the hand launch, as a scenario of its own.
sed -e 's|^duration_s = .*|duration_s = 4.0|' \
  -e "s|\"../../airframes|\"$root/airframes|" \
  -e '/^\[\[assertions\]\]/,$d' \
  "$root/scenarios/fixed-wing/x8-hand-launch.toml" > "$film/launch.toml"
(cd "$root" && cargo run -p mjk-cli --release -- run "$film/launch.toml" --log "$film/launch.json")

(cd "$root/viewer" && npx playwright test --config tests/screenshots/playwright.config.ts film --workers 1)

ffmpeg -y -loglevel error \
  -i "$film/launch.webm" -i "$film/load.webm" -i "$film/crash.webm" \
  -filter_complex '[0:v]trim=0:4,setpts=PTS-STARTPTS[a];
    [1:v]trim=1.5:5,setpts=PTS-STARTPTS[b];
    [2:v]trim=3.5:7.5,setpts=PTS-STARTPTS[c];
    [a][b][c]concat=n=3:v=1,fps=12.5,scale=720:-2:flags=lanczos' \
  -c:v libwebp_anim -quality 60 -compression_level 6 -loop 0 \
  "$root/assets/readme/flight.webp"
