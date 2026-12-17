#!/bin/bash
# scripts/oss_check/portlib.sh  (phonevio, OrbSlamSwift verification)
#
# Builds the Swift port (every *.swift file of an OrbSlamSwift folder) ONCE per port version into a cached
# static library + module, and prints the folder that holds them:
#
#   portlib.sh <OrbSlamSwift folder> [swiftc code-generation flags...]      (default flags: -O -wmo -swift-version 5)
#   -> prints <cache>/<key>, which holds libOrbSlamSwift.a, OrbSlamSwift.swiftmodule, build.log, key.txt
#
# The check builds use it through portswiftc.sh (a drop-in swiftc wrapper); see the header of portswiftc.sh.
#
# Library: swiftc <flags> -module-name OrbSlamSwift -enable-testing -emit-library -static -emit-module, the port's
# files in glob order (as the checks passed them before). -enable-testing lets every check's main.swift reach the
# port's internal symbols (portswiftc.sh imports the module with -testable-import-module, the implicit form of
# `@testable import OrbSlamSwift`). Only flags that change the code of the port belong
# in the flags (-O / -Onone / -Osize, -wmo, -g, -swift-version, -sanitize=..., -target, -sdk, -D); link flags
# (-framework, -l, -L, -I) are the business of the check's own compile.
#
# Key (folder name) = sha256 of: this script's format version, the flags, `swiftc --version`, the toolchain and SDK
# paths and SDK version, and for every *.swift file of the folder (sorted by name) its name and sha256. So any copy of
# the port (a sandbox, a patched copy) gets its own entry, and the same sources share one entry wherever they lie.
#
# Parallel use: one builder per key (a lock folder <key>.lock with the builder's pid and start time; a lock whose
# process is gone is stale and is taken over); the others wait. The library is built in a temporary folder and
# renamed into place, so an entry that exists is complete.
#
# Environment:
#   OSS_PORTLIB_CACHE      cache folder (default ~/.cache/oss_portlib)
#   OSS_PORTLIB_KEEP_DAYS  entries not used for this many days are removed after a new build (default 14)
#   OSS_PORTLIB_QUIET=1    no progress messages on stderr
# Exit codes: 0 ok (path on stdout), 1 build failed (log on stderr), 2 usage, 3 the folder imports the C module
# ORBSLAM3 (an old snapshot; not supported, the caller compiles the old way).
#
# This file is part of the verification of a translation of ORB-SLAM3 and is therefore under the GNU General Public
# License, version 3 or later.
set -uo pipefail
FORMAT="portlib v1"
if [ $# -lt 1 ] || [ ! -d "$1" ]; then echo "usage: portlib.sh <OrbSlamSwift folder> [swiftc flags...]" >&2; exit 2; fi
PORT="$(cd "$1" && pwd)"; shift
FLAGS=("$@"); [ ${#FLAGS[@]} -gt 0 ] || FLAGS=(-O -wmo -swift-version 5)
CACHE="${OSS_PORTLIB_CACHE:-$HOME/.cache/oss_portlib}"
say() { [ "${OSS_PORTLIB_QUIET:-0}" = 1 ] || echo "portlib: $*" >&2; }

shopt -s nullglob
FILES=("$PORT"/*.swift)
shopt -u nullglob
[ ${#FILES[@]} -gt 0 ] || { echo "portlib: no .swift files in $PORT" >&2; exit 2; }
if grep -q "^import ORBSLAM3" "${FILES[@]}"; then echo "portlib: $PORT imports ORBSLAM3 (old snapshot)" >&2; exit 3; fi
# FILES: the glob order, as the checks' "$SWIFTDIR"/*.swift passed them to swiftc before; the key lists the
# names in byte order (independent of the locale)

SWIFTC=(xcrun --sdk macosx swiftc)
KEYTXT="$({
  echo "$FORMAT"
  echo "flags: ${FLAGS[*]}"
  "${SWIFTC[@]}" --version 2>&1
  echo "swiftc: $(xcrun --sdk macosx --find swiftc)"
  echo "sdk: $(xcrun --sdk macosx --show-sdk-path) $(xcrun --sdk macosx --show-sdk-version)"
  for f in "${FILES[@]}"; do echo "$(basename "$f") $(shasum -a 256 < "$f" | cut -d' ' -f1)"; done | LC_ALL=C sort
})"
KEY="$(printf '%s\n' "$KEYTXT" | shasum -a 256 | cut -c1-24)"
D="$CACHE/$KEY"
mkdir -p "$CACHE"

if [ -d "$D" ]; then touch "$D"; echo "$D"; exit 0; fi

# ---- one builder per key
LOCK="$D.lock"
start_of() { ps -o lstart= -p "$1" 2>/dev/null | tr -s ' '; }
ME="$$ $(start_of $$)"
waited=0
while :; do
  if [ -d "$D" ]; then touch "$D"; echo "$D"; exit 0; fi
  if mkdir "$LOCK" 2>/dev/null; then echo "$ME" > "$LOCK/owner"; break; fi
  o="$(cat "$LOCK/owner" 2>/dev/null || true)"; pid="${o%% *}"
  if [ -n "$o" ] && { ! kill -0 "$pid" 2>/dev/null || [ "$(start_of "$pid")" != "${o#* }" ]; }; then
    say "stale lock of pid $pid, taking it over"; rm -rf "$LOCK"; continue
  fi
  [ $waited = 0 ] && say "waiting for the build of $KEY by pid ${pid:-?}"; waited=1
  sleep 2
done
T="$CACHE/.tmp.$KEY.$$"
trap 'rm -rf "$T"; [ "$(cat "$LOCK/owner" 2>/dev/null)" = "$ME" ] && rm -rf "$LOCK"' EXIT
trap 'exit 130' INT; trap 'exit 143' TERM; trap 'exit 129' HUP
if [ -d "$D" ]; then touch "$D"; echo "$D"; exit 0; fi   # built while this one waited for the lock

rm -rf "$T"; mkdir -p "$T"
{ printf '%s\n' "$KEYTXT"; echo "port folder: $PORT"; echo "built: $(date '+%Y-%m-%d %H:%M:%S')"; } > "$T/key.txt"
say "building the port library $KEY (${FLAGS[*]}) from $PORT"
t0=$(date +%s)
if ! ( cd "$T" && "${SWIFTC[@]}" "${FLAGS[@]}" -module-name OrbSlamSwift -enable-testing -parse-as-library \
       -emit-library -static -emit-module -emit-module-path "$T/OrbSlamSwift.swiftmodule" \
       "${FILES[@]}" -o "$T/libOrbSlamSwift.a" ) > "$T/build.log" 2>&1; then
  cp "$T/build.log" "$CACHE/failed-$KEY.log"
  grep -E "error" -A3 "$T/build.log" | head -40 >&2
  echo "portlib: the port library failed to build (log: $CACHE/failed-$KEY.log)" >&2
  exit 1
fi
echo "seconds: $(( $(date +%s) - t0 ))" >> "$T/key.txt"
rm -f "$CACHE/failed-$KEY.log"
mv "$T" "$D" || { echo "portlib: could not move $T to $D" >&2; exit 1; }
say "built $D in $(( $(date +%s) - t0 )) s"

# prune entries not used for OSS_PORTLIB_KEEP_DAYS days, and temporary folders of builders that died
find "$CACHE" -mindepth 1 -maxdepth 1 -type d -name '[0-9a-f]*' ! -name '*.lock' -mtime +"${OSS_PORTLIB_KEEP_DAYS:-14}" \
  -exec rm -rf {} + 2>/dev/null
find "$CACHE" -mindepth 1 -maxdepth 1 -type d -name '.tmp.*' -mtime +1 -exec rm -rf {} + 2>/dev/null
echo "$D"
