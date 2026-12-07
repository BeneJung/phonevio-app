#!/bin/bash
# run_orb.sh <binary> <source recording> <work dir> <label> [replay options...]
# Replays the recording with ORB-SLAM3 following it (semilive_check replay ... orb=1), keeps both results and the
# log in <work dir>/results/<label>, prints one line: whether the result computed while recording was used, its
# start, the backlog at the stop and the times from the stop, and its distance to ARKit against the pass after the
# recording's. With samestart=1 also whether it equals ORB-SLAM3 after the recording started the same way (the
# path). Deletes the replayed recording.
B="$1"; SRC="$2"; W="$3"; L="$4"; shift 4
REC="$W/rec_$L"; OUT="$W/results/$L"
rm -rf "$REC" "$OUT"; mkdir -p "$OUT"
DOM=$(basename "$B")
defaults delete "$DOM" >/dev/null 2>&1
/usr/bin/time -l "$B" replay "$SRC" "$REC" orb=1 "$@" 2>&1 | grep -v '^Sleeping' > "$OUT/log.txt"
defaults delete "$DOM" >/dev/null 2>&1
for d in phone_vio phone_vio_during; do [ -d "$REC/$d" ] && mv "$REC/$d" "$OUT/$d"; done
python3 - "$OUT" <<'PY'
import json, sys, os, filecmp
o = sys.argv[1]
def load(p):
    try: return json.load(open(os.path.join(o, p)))
    except Exception: return {}
d = load("phone_vio_during/orbslam3_timing.json").get("during_recording", {})
s1, s2 = load("phone_vio_during/orbslam3_summary.json"), load("phone_vio/orbslam3_summary.json")
def cm(s): a = s.get("arkit", {}); return f"{100*a['rmse_m']:.1f}/{100*a.get('rmse_scaled_m',0):.1f}cm cov {a.get('covered',0):.2f}" if a else "-"
b = d.get("backlog_at_stop", {})
line = (f"used={d.get('used')} {d.get('not_used_because','')!s:.60} | from {d.get('delay_from','-')}, used {1000*d.get('delay_used_s',float('nan')):.2f} ms, "
        f"final {1000*d.get('delay_final_s',float('nan')):.2f} ms, started at {d.get('started_at_s',float('nan')):.1f} s | done before stop "
        f"{d.get('frames_done_before_stop')}/{d.get('frames_total')}, backlog {b.get('frames')} fr {b.get('video_s',0):.1f} s | stop to: backlog "
        f"{d.get('stop_to_backlog_done_s',0):.1f} s, end {d.get('stop_to_end_done_s',0):.1f} s, result {d.get('stop_to_result_s',0):.1f} s | "
        f"pauses {d.get('pauses',{}).get('count')} | ARKit during {cm(s1)}, after {cm(s2)}")
same = os.path.join(o, "phone_vio/orbslam3_samestart_trajectory.txt")
if os.path.exists(same):
    t = os.path.join(o, "phone_vio_during/orbslam3_trajectory.txt")
    line += f" | same start: path {'SAME' if os.path.exists(t) and filecmp.cmp(t, same, shallow=False) else 'DIFFERS'}"
print(line)
PY
grep -E "^recorded:|stop to ORB|reference ORB|same start|maximum resident" "$OUT/log.txt" | tr '\n' ' ' | sed 's/  */ /g'; echo
[ "$KEEP_REC" = 1 ] || rm -rf "$REC"
