#!/bin/bash
# run_one.sh <binary> <source recording> <work dir> <label> [replay options...]
# Replays the recording (semilive_check replay), compares the result computed during the recording
# (phone_vio_during) with the pass after it (phone_vio) file by file, keeps both and the log in
# <work dir>/results/<label>, and deletes the replayed recording (its video is large).
B="$1"; SRC="$2"; W="$3"; L="$4"; shift 4
H="$(cd "$(dirname "$0")" && pwd)"
REC="$W/rec_$L"; OUT="$W/results/$L"
rm -rf "$REC" "$OUT"; mkdir -p "$OUT"
DOM=$(basename "$B")
defaults delete "$DOM" >/dev/null 2>&1
/usr/bin/time -l "$B" replay "$SRC" "$REC" "$@" 2>&1 | grep -v '^Sleeping' > "$OUT/log.txt"
defaults delete "$DOM" >/dev/null 2>&1
for d in phone_vio phone_vio_during; do [ -d "$REC/$d" ] && mv "$REC/$d" "$OUT/$d"; done
python3 "$H/compare.py" "$OUT/phone_vio_during" "$OUT/phone_vio" > "$OUT/compare.txt"; ok=$?
python3 - "$OUT" <<'PY'
import json, sys, os
o = sys.argv[1]
try: d = json.load(open(os.path.join(o, "phone_vio_during", "timing.json"))).get("during_recording", {})
except Exception as e: d = {"error": str(e)}
b = d.get("backlog_at_stop", {})
print(f"used={d.get('used')} {d.get('not_used_because','')} backlog_frames={b.get('frames')} backlog_s={b.get('video_s',0):.2f} "
      f"stop_to_backlog={d.get('stop_to_backlog_done_s',0):.2f} stop_to_result={d.get('stop_to_result_s',0):.2f} "
      f"dropped={d.get('recorder_dropped_frames')} waited={d.get('writer_waited_s',0):.3f} pauses={d.get('pauses',{}).get('count')} "
      f"join_s={d.get('join',{}).get('s',0):.2f}")
PY
echo "$L: $(head -c 300 "$OUT/compare.txt" | head -1 | cut -c1-60) $(grep -E 'stop to result|reference pass|recorded:' "$OUT/log.txt" | tr '\n' ' ')"
[ "$KEEP_REC" = 1 ] || rm -rf "$REC"
exit $ok
