#!/bin/bash
# PhoneVIO: ROS 2 bridge, live check. Replays a recording through the live bridge (Foxglove
# WebSocket server and rosbridge client at once) and checks both with the Python checkers:
# foxglove_check.py (four Foxglove clients) and mock_rosbridge.py (a strict stand-in for
# rosbridge_server). The reference is a bag of the same recording written by ros_export.
#
#   scripts/ros_live_check/run_check.sh <run folder> <trajectory> <output folder> [ply]
#     <run folder>: code/runs/<rec> (holding euroc/) or the EuRoC folder itself
#   Environment: PY (python with websockets, mcap, mcap-ros2-support, rosbags, numpy, pillow),
#     FOXGLOVE_PORT (18765), ROSBRIDGE_PORT (19090), DROP_AFTER (300; 0 = no reconnect test),
#     EXTRA (more options for ros_live_replay, e.g. "--image-hz 5"; the checkers get the
#     rate options from CHECK_RATES, e.g. "--image-hz 5").
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
REC="$1"; TRAJ="$2"; OUT="$3"; PLY="${4:-}"
PY="${PY:-python3}"
FXP="${FOXGLOVE_PORT:-18765}"; RBP="${ROSBRIDGE_PORT:-19090}"; DROP="${DROP_AFTER:-300}"
EXTRA="${EXTRA:-}"; CHECK_RATES="${CHECK_RATES:-}"
EUROC="$REC"; [ -d "$REC/euroc/mav0" ] && EUROC="$REC/euroc"
mkdir -p "$OUT"

"$HERE/build.sh" "$OUT/ros_live_replay"
"$HERE/../ros_export/build.sh" "$OUT/ros_export"
PLYARG=(); [ -n "$PLY" ] && PLYARG=(--ply "$PLY")
"$OUT/ros_export" "$REC" "$OUT/ref.mcap" --trajectory "$TRAJ" ${PLYARG[@]+"${PLYARG[@]}"} > "$OUT/ref_export.txt"

"$PY" "$HERE/mock_rosbridge.py" --port "$RBP" --bag "$OUT/ref.mcap" --drop-after "$DROP" $CHECK_RATES \
    --out "$OUT/rosbridge.json" > "$OUT/rosbridge.txt" 2>&1 &
MOCK=$!
"$PY" "$HERE/foxglove_check.py" --url "ws://127.0.0.1:$FXP" --bag "$OUT/ref.mcap" --recording "$EUROC" $CHECK_RATES \
    --out "$OUT/foxglove.json" > "$OUT/foxglove.txt" 2>&1 &
FOX=$!
sleep 1
"$OUT/ros_live_replay" "$REC" --trajectory "$TRAJ" ${PLYARG[@]+"${PLYARG[@]}"} --foxglove-port "$FXP" --rosbridge "ws://127.0.0.1:$RBP" \
    --wait-subscribers 3 --wait-rosbridge $EXTRA > "$OUT/stats.txt" 2> "$OUT/replay.log" || { echo "replay failed"; tail "$OUT/replay.log"; }
RC=0
wait $FOX || RC=1
kill -INT $MOCK; wait $MOCK || RC=1
cat "$OUT/foxglove.txt" "$OUT/rosbridge.txt"
grep STATS "$OUT/stats.txt" || true
echo "live check: $([ $RC = 0 ] && echo ALL PASSED || echo FAILED)  (logs in $OUT)"
exit $RC
