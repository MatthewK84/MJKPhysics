#!/usr/bin/env bash
# Flies one of the missions in this directory with PX4 (#75):
#
#   autopilots/px4/fly.sh x500-mission [OUT]
#
# It takes PX4's own build of the version below, checks that it is the one we know, and runs it beside
# `mjk sitl px4`. OUT, target/px4/MISSION if absent, then has the run log, run.json, what both programs said
# and PX4's log. The exit code is that of `mjk`.
#
# MJK is the program to run, target/release/mjk if it is not set, and SPEEDUP how many times faster than
# time the flight may go, as fast as it can if it is not set. With SPEEDUP=1, watch it in QGroundControl,
# which finds PX4 by itself on this computer.
set -euo pipefail

readonly VERSION=1.18.0
# The layer with /opt/px4 in the image px4io/px4-sitl:v1.18.0-amd64. Its name is its SHA-256.
readonly LAYER=ac7c45f93f2e2ab584473921070abcd003715769616a15d5cada63779343dcff
readonly IMAGE=px4io/px4-sitl
readonly HERE=$(cd "$(dirname "$0")" && pwd)
readonly ROOT=$(cd "$HERE/../.." && pwd)
readonly MISSION=${1:?name a mission, such as x500-mission}
readonly OUT=$(realpath -m "${2:-$ROOT/target/px4/$MISSION}")
readonly CACHE=$ROOT/target/px4/$VERSION
readonly MJK=$(realpath "${MJK:-$ROOT/target/release/mjk}")

if [[ ! -f $HERE/$MISSION/scenario.toml ]]; then
  echo "there is no mission $MISSION" >&2
  exit 2
fi

# Downloads the layer unless it is there, and checks and unpacks it either way.
fetch() {
  local token
  mkdir -p "$CACHE"
  if [[ ! -f $CACHE/px4.tar.gz ]]; then
    token=$(curl --fail --silent --show-error --retry 3 \
      "https://auth.docker.io/token?service=registry.docker.io&scope=repository:$IMAGE:pull" |
      sed -n 's/.*"token":"\([^"]*\)".*/\1/p')
    curl --fail --silent --show-error --location --retry 3 --output "$CACHE/px4.tar.gz" \
      --header "Authorization: Bearer $token" \
      "https://registry-1.docker.io/v2/$IMAGE/blobs/sha256:$LAYER"
  fi
  echo "$LAYER  $CACHE/px4.tar.gz" | sha256sum --check --quiet
  rm -rf "$CACHE/opt"
  tar -xzf "$CACHE/px4.tar.gz" -C "$CACHE" --no-same-owner opt/px4
}

# PX4 takes a setting from the environment, as PX4_PARAM_ and its name.
settings() {
  local name value
  while read -r name value; do
    if [[ -n $name && $name != \#* ]]; then
      export "PX4_PARAM_$name=$value"
    fi
  done <"$HERE/$MISSION/settings.param"
}

fetch
rm -rf "$OUT"
mkdir -p "$OUT"
cd "$OUT"
ln -s "$CACHE/opt/px4/etc" etc
"$MJK" sitl px4 "$HERE/$MISSION/scenario.toml" --mission "$HERE/$MISSION/mission.waypoints" \
  ${SPEEDUP:+--speed "$SPEEDUP"} --log run.json >mjk.txt 2>&1 &
mjk=$!
trap 'kill -KILL $(jobs -p) 2>/dev/null || true; wait 2>/dev/null || true' EXIT
settings
# It looks for `mjk` until that listens.
PX4_SIM_MODEL=none_iris "$CACHE/opt/px4/bin/px4" -d >px4.txt 2>&1 &
code=0
wait "$mjk" || code=$?
cat mjk.txt
exit "$code"
