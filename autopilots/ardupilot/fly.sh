#!/usr/bin/env bash
# Flies one of the missions in this directory with ArduPilot (#74):
#
#   autopilots/ardupilot/fly.sh x500-mission [OUT]
#
# It takes ArduPilot's own build of the version below, checks that it is the one we know, and runs it
# beside `mjk sitl ardupilot`. OUT, target/ardupilot/MISSION if absent, then has the run log, run.json,
# what both programs said and ArduPilot's log. The exit code is that of `mjk`.
#
# MJK is the program to run, target/release/mjk if it is not set, and SPEEDUP how many times faster than
# time the flight may go, 100 if it is not set. With SPEEDUP=1, watch it in QGroundControl, which finds
# ArduPilot by itself on this computer.
set -euo pipefail

readonly VERSION=4.7.3
readonly HERE=$(cd "$(dirname "$0")" && pwd)
readonly ROOT=$(cd "$HERE/../.." && pwd)
readonly MISSION=${1:?name a mission, such as x500-mission}
readonly OUT=$(realpath -m "${2:-$ROOT/target/ardupilot/$MISSION}")
readonly CACHE=$ROOT/target/ardupilot/$VERSION
readonly MJK=$(realpath "${MJK:-$ROOT/target/release/mjk}")

# The program that flies the mission, ArduPilot's name for its vehicle, and the number of its AUTO mode.
case $MISSION in
  x500-*) program=arducopter vehicle=Copter auto=3 ;;
  x8-*) program=arduplane vehicle=Plane auto=10 ;;
  *) echo "there is no mission $MISSION" >&2; exit 2 ;;
esac

# Downloads the program unless it is there, and checks it either way.
fetch() {
  mkdir -p "$CACHE"
  if [[ ! -f $CACHE/$program ]]; then
    curl --fail --silent --show-error --location --retry 3 --output "$CACHE/$program" \
      "https://firmware.ardupilot.org/$vehicle/stable-$VERSION/SITL_x86_64_linux_gnu/$program"
  fi
  grep "  $program\$" "$HERE/programs.sha256" | (cd "$CACHE" && sha256sum --check --quiet)
  chmod +x "$CACHE/$program"
}

# What ArduPilot reads, in a directory of its own.
prepare() {
  rm -rf "$OUT"
  mkdir -p "$OUT/scripts"
  cp "$HERE/mission.lua" "$OUT/scripts/"
  cp "$HERE/$MISSION/mission.waypoints" "$HERE/$MISSION/settings.param" "$OUT/"
  echo "$auto" >"$OUT/auto-mode"
}

# How `mjk` says to start ArduPilot, once it listens.
home() {
  local place
  for _ in {1..100}; do
    place=$(sed -n 's/.*--home \([^ ]*\).*/\1/p' mjk.txt)
    if [[ -n $place ]]; then
      echo "$place"
      return
    fi
    kill -0 "$mjk" 2>/dev/null || break
    sleep 0.1
  done
  cat mjk.txt >&2
  return 1
}

fetch
prepare
cd "$OUT"
: >mjk.txt
"$MJK" sitl ardupilot "$HERE/$MISSION/scenario.toml" --log run.json >mjk.txt 2>&1 &
mjk=$!
# ArduPilot does not heed a request to stop while it waits for an answer.
trap 'kill -KILL $(jobs -p) 2>/dev/null || true; wait 2>/dev/null || true' EXIT
place=$(home)
"$CACHE/$program" --model JSON:127.0.0.1 --home "$place" --speedup "${SPEEDUP:-100}" \
  --defaults settings.param --serial0 udpclient:127.0.0.1:14550 \
  --serial1 none --serial2 none >ardupilot.txt 2>&1 &
code=0
wait "$mjk" || code=$?
cat mjk.txt
exit "$code"
