#!/usr/bin/env bash
# The checks of docs/live-link.md, every one, each with a verdict.
#
#   scripts/check_live.sh <run6 imglog dir> [work dir]
#
# <run6> is imglog_run6_20260907_143036 at full size: the checksums below are its poses on
# the CPU lane. The work dir (default out/check_live, removed first) gets a halved copy of
# the log, 2.6 GB, which is deleted at the end unless KEEP=1, and every run's output.
#
# It takes about 17 minutes, and for the checks at the log's pace the machine has to be
# LEFT ALONE meanwhile. Those feed run6 at 20 fps and expect every set to be tracked; a
# build running beside one cost it 88 sets. A check that fails that way says how many sets
# were dropped behind - bytes that differ with nothing dropped are the real failure.
#
# It listens on its own port (LINK, default tcp:127.0.0.1:47801), so a live VIO on the
# default one is not in its way. Exit status: 0 when every check holds.
set -uo pipefail
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$REPO" || exit 2
refuse() { echo "REFUSING: $*" >&2; exit 2; }
[ $# -ge 1 ] || refuse "usage: scripts/check_live.sh <run6 imglog dir> [work dir]"
FULL="$1"
S="${2:-$REPO/out/check_live}"
LINK="${LINK:-tcp:127.0.0.1:47801}"
B=rust/target/release/slamrs-lc
REF=config/slamrs/bev_vio_config.json
FAST=config/slamrs/bev_vio_config_fast.json
[ -x "$B" ] || refuse "no $B: scripts/setup.sh builds it"
{ [ -f "$FULL/cam1.raw" ] && [ -f "$FULL/imu0.csv" ]; } || refuse "$FULL is not an imglog directory"

# The pose columns of run6 (cut -d, -f1-20 | md5sum), CPU lane.
E_ALL=47eb6773ce207304fc14a0df11e9acff     # replay, reference profile, all 1758 rows
E_REF=5bfe194eb53491972e9fdd5c7b0ce56d     # its 1746 rows with status 1
E_FAST=ae99065883ab66df2b8f0d70babb2a8a    # the same rows of the fast profile's replay
E_STILL=71c1aedbb2cf274f84b09ef68eba1a0b   # live --start still, fast profile, 1746 rows
E_MOTION=e489e0b17b063ad14a75a405e06b75db  # live --start motion, fast profile, 1571 rows

FAILED=0
md5() { cut -d, -f1-20 "$1" | md5sum | cut -c1-32; }
md5_tracked() { awk -F, 'NR==1 || $2==1' "$1" | cut -d, -f1-20 | md5sum | cut -c1-32; }
verdict() {  # what, got, expected
  if [ "$2" = "$3" ]; then
    echo "ok    $1"
  else
    echo "FAIL  $1: $2, expected $3"
    FAILED=$((FAILED + 1))
  fi
}
LIVE=""
live() {  # name, live args...: starts a VIO for one run; the caller feeds it, then `fed`
  local name=$1; shift
  "$B" live --once --listen "$LINK" --out "$S/$name" --status-s 0 "$@" > "$S/$name.log" 2>&1 &
  LIVE=$!
  for _ in $(seq 1 300); do
    grep -q "listening on" "$S/$name.log" 2>/dev/null && return 0
    kill -0 "$LIVE" 2>/dev/null || break
    sleep 0.2
  done
  echo "FAIL  $name: live did not start listening on $LINK: $(tail -1 "$S/$name.log")"
  FAILED=$((FAILED + 1))
  return 1
}
fed() {  # name, what, expected
  wait "$LIVE"
  local got=none
  [ -f "$S/$1/slamrs_vio.csv" ] && got=$(md5 "$S/$1/slamrs_vio.csv")
  verdict "$2" "$got" "$3"
  [ "$got" = "$3" ] || grep -E "^live: [0-9]+ of |did not start|rror" "$S/$1.log" | cut -c1-200 | sed 's/^/        /'
}
run() {  # name, what, expected, feed args, live args...
  local name=$1 what=$2 expected=$3 feed_args=$4; shift 4
  live "$name" "$@" || return
  # shellcheck disable=SC2086  # feed_args is a list of arguments on purpose
  "$B" feed "$S/half" --to "$LINK" $feed_args > "$S/$name.feed.log" 2>&1
  fed "$name" "$what" "$expected"
}

rm -rf "$S"
mkdir -p "$S"
echo "run6: $FULL    output: $S    $(date +%T)"

if make -s -C link/cpp test | tail -1 | grep -q "selftest passed"; then
  echo "ok    link_tool selftest"
else
  echo "FAIL  link_tool selftest (make -C link/cpp test)"
  FAILED=$((FAILED + 1))
fi

"$B" replay "$FULL" "$S/replay_ref" --no-lc > "$S/replay_ref.log" 2>&1
verdict "replay, reference profile, every row" "$(md5 "$S/replay_ref/slamrs_vio.csv")" $E_ALL
verdict "replay, the rows it tracked" "$(md5_tracked "$S/replay_ref/slamrs_vio.csv")" $E_REF
"$B" replay "$FULL" "$S/replay_fast" --no-lc --config $FAST > "$S/replay_fast.log" 2>&1
verdict "replay, fast profile, the rows it tracked" "$(md5_tracked "$S/replay_fast/slamrs_vio.csv")" $E_FAST
"$B" halve "$FULL" "$S/half" > "$S/halve.log" 2>&1
"$B" replay "$S/half" "$S/replay_half" --no-lc > "$S/replay_half.log" 2>&1
verdict "the halved log replays as the full-size one" "$(md5 "$S/replay_half/slamrs_vio.csv")" $E_ALL

echo "--- without a clock"
run all_ref "live --policy all --start replay, reference profile = the replay" $E_REF \
  "--lossless" --policy all --start replay --config $REF
run all_ref_late "the same with the IMU 30 ms behind the frames" $E_REF \
  "--lossless --frame-delay-ms -30" --policy all --start replay --config $REF
if live cpp_ref --policy all --start replay --config $REF; then
  link/cpp/build/link_tool send "$FULL" --to "$LINK" > "$S/cpp_ref.feed.log" 2>&1
  fed cpp_ref "the same fed by the C++ sender from the full-size log" $E_REF
fi
run all_still "live --policy all --start still" $E_STILL "--lossless" --policy all --start still
run all_motion "live --policy all (the motion start)" $E_MOTION "--lossless" --policy all

echo "--- at the log's pace: only valid on a machine left alone"
run rt_replay "live --start replay at 20 fps = the fast profile's replay" $E_FAST \
  "--rate 1" --start replay
run rt_still "live --start still at 20 fps = without a clock" $E_STILL "--rate 1" --start still
run rt_motion "live at 20 fps (the motion start) = without a clock" $E_MOTION "--rate 1"
run rt_motion_late "the same with the IMU 30 ms behind the frames" $E_MOTION \
  "--rate 1 --frame-delay-ms -30"
run rt_replay_late85 "live --start replay at 20 fps, the IMU 85 ms behind" $E_FAST \
  "--rate 1 --frame-delay-ms -85" --start replay

[ "${KEEP:-0}" = "1" ] || rm -rf "$S/half"
echo "$(date +%T)  $([ "$FAILED" = 0 ] && echo "every check holds" || echo "$FAILED CHECK(S) FAILED - outputs in $S")"
[ "$FAILED" = 0 ]
