#!/bin/bash
# Makes vocabulary/ORBvoc.bin, the ORB vocabulary the app ships (not in git: 49 MB).
#   scripts/make_vocabulary/build.sh [<ORBvoc.txt or ORBvoc.txt.tar.gz>]
# Without an argument it downloads upstream ORB-SLAM3's Vocabulary/ORBvoc.txt.tar.gz (commit
# 4452a3c, the commit the port translates). The converter is the port's own text loader plus a
# writer of the binary layout (main.swift); it checks that the file loads back identically.
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
APP="$(cd "$HERE/../.." && pwd)"
PORT="$APP/StrayScanner/OrbSlamSwift"
WORK="$(mktemp -d)"
trap 'rm -rf "$WORK"' EXIT

SRC="${1:-}"
if [ -z "$SRC" ]; then
  echo "downloading ORBvoc.txt.tar.gz (upstream ORB-SLAM3, commit 4452a3c)"
  curl -L --fail -o "$WORK/ORBvoc.txt.tar.gz" \
    "https://github.com/UZ-SLAMLab/ORB_SLAM3/raw/4452a3c4ab75b1cde34e5505a36ec3f9edcdc4c4/Vocabulary/ORBvoc.txt.tar.gz"
  SRC="$WORK/ORBvoc.txt.tar.gz"
fi
case "$SRC" in
  *.tar.gz) tar -xzf "$SRC" -C "$WORK"; TXT="$WORK/ORBvoc.txt" ;;
  *) TXT="$SRC" ;;
esac

swiftc -O -swift-version 5 "$PORT/ORBVocabulary.swift" "$PORT/DBoW2.swift" "$HERE/main.swift" -o "$WORK/make_vocabulary"
mkdir -p "$APP/vocabulary"
"$WORK/make_vocabulary" "$TXT" "$APP/vocabulary/ORBvoc.bin"
