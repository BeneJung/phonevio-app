#!/bin/bash
# join_proof.sh <binary> <source recording> <work dir> <python src folder (code/src)>
# PYTHON: a Python with OpenCV (code/.venv/bin/python), else python3.
# The video written in pieces and joined, against its pieces and against one file:
#  1. replay with pieces of 2 s, no frame left out, pieces kept (PhoneVIO off);
#  2. every picture of rgb.mp4 against the pieces' (semilive_check pixels: full size, 480, 240 rows);
#  3. ffmpeg's frame hashes of rgb.mp4 against those of the pieces one after another;
#  4. the Python importer: first_frame_lost, and OpenCV's frame count against the rows;
#  5. the same replay in one file: sizes, and the pass's distance to ARKit on both videos.
# Deletes the replays at the end.
B="$1"; SRC="$2"; W="$3"; PY="$4"
H="$(cd "$(dirname "$0")" && pwd)"
N=$(basename "$SRC"); P="$W/J_$N"; O="$W/J1_$N"
"$B" replay "$SRC" "$P" pace=0 pieces=2 own=0 keep=1 nodrop=1 2>&1 | grep -E "join|path" | tr '\n' ' '; echo
"$B" replay "$SRC" "$O" pace=0 pieces=0 own=0 nodrop=1 2>&1 | grep -E "path" | tr '\n' ' '; echo
echo "pixels: $("$B" pixels "$P/rgb.mp4" "$P/rgb.parts" 2>&1 | tr "\n" " ")"
ffmpeg -v error -i "$P/rgb.mp4" -f framemd5 - | grep -v '^#' | awk -F, '{print $NF}' > "$W/j.md5"
: > "$W/p.md5"
for f in "$P"/rgb.parts/[0-9]*.mp4; do ffmpeg -v error -i "$f" -f framemd5 - | grep -v '^#' | awk -F, '{print $NF}' >> "$W/p.md5"; done
echo "ffmpeg frames joined $(wc -l < "$W/j.md5"), pieces $(wc -l < "$W/p.md5"), hashes $(cmp -s "$W/j.md5" "$W/p.md5" && echo identical || echo DIFFERENT)"
PYTHONPATH="$PY" "${PYTHON:-python3}" - "$P" <<'PY'
import sys, cv2
from pathlib import Path
from phonevio.video import first_frame_lost
p = Path(sys.argv[1])
rows = sum(1 for _ in open(p / "odometry.csv")) - 1
cap = cv2.VideoCapture(str(p / "rgb.mp4")); n = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
k = 0
while cap.grab(): k += 1
print(f"python: first_frame_lost {first_frame_lost(p / 'rgb.mp4')}, OpenCV frames {k} (header {n}), rows {rows}")
PY
python3 - "$P" "$O" <<'PY'
import sys, json, os
p, o = sys.argv[1:]
def a(d):
    s = json.load(open(os.path.join(d, "phone_vio", "summary.json")))
    return s.get("arkit", {}).get("rmse_m"), s.get("path_m")
print(f"size pieces joined {os.path.getsize(p + '/rgb.mp4') / 1e6:.2f} MB, one file {os.path.getsize(o + '/rgb.mp4') / 1e6:.2f} MB; "
      f"own pass arkit rmse / path: pieces {a(p)}, one file {a(o)}")
PY
rm -rf "$P" "$O" "$W/j.md5" "$W/p.md5"
