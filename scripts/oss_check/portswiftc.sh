#!/bin/bash
# scripts/oss_check/portswiftc.sh  (phonevio, OrbSlamSwift verification)
#
# Drop-in replacement for a check build's `swiftc ... "$SWIFTDIR"/*.swift <check files> -o <binary>`: the port is
# compiled once per port version into a cached library (portlib.sh), and only the check's own files are compiled here.
#
#   portswiftc.sh <OrbSlamSwift folder> <compiler command> <the old swiftc arguments without "$SWIFTDIR"/*.swift>
#   e.g.  portswiftc.sh "$SWIFTDIR" swiftc -O -wmo -swift-version 5 -framework Accelerate "$HERE/main.swift" -o "$OUT/x"
#         portswiftc.sh "$SWIFTDIR" xcrun --sdk macosx swiftc -O -swift-version 5 ... "$HERE/main.swift" -o "$OUT/x"
#
# What it does:
#   1. The code-generation flags among the arguments (-O / -Onone / -Osize / -Ounchecked, -wmo, -g, -swift-version,
#      -sanitize=..., -target, -sdk, -D) select the library variant: portlib.sh <folder> <those flags>, so a check
#      built with -O gets a library built with -O, one built with -O -wmo a library built with -O -wmo, etc.
#   2. The compiler command runs with the same arguments in the same order, plus
#        -I <library folder> -Xfrontend -testable-import-module -Xfrontend OrbSlamSwift
#        -Xlinker -force_load -Xlinker <library folder>/libOrbSlamSwift.a
#      -testable-import-module imports the port into every check file as `@testable import OrbSlamSwift` would (the
#      library is built with -enable-testing), so the check files stay unchanged (also the ones outside oss_check,
#      e.g. oss_run/DatasetReaders.swift), with their own paths and line numbers (#filePath, diagnostics).
#      -force_load links every object of the library, as the old build did (a protocol conformance in a file that
#      nothing references by name stays in).
#
# A port folder without OrbSlamOptions.apply(_:) (the app's port) gets the
# check-only shim ../plainport_shims/OrbSlamOptionsApply.swift added to the check's files, because most checks
# parse OSS_OPTIONS with it. The shim knows only threads and registerTimes.
#
# OSS_PORTLIB_TIMELOG=<file>: append one line per call: seconds for the library (0 when cached), seconds for the
# check's compile, mode, output file.
#
# OSS_PORTLIB=0: the old build, exactly: the compiler command with the port's files inserted in front of the first
# .swift argument (the old "$SWIFTDIR"/*.swift position). Also used automatically for a folder that imports the C
# module ORBSLAM3 (old snapshots).
#
# This file is part of the verification of a translation of ORB-SLAM3 and is therefore under the GNU General Public
# License, version 3 or later.
set -uo pipefail
if [ $# -lt 2 ] || [ ! -d "$1" ]; then
  echo "usage: portswiftc.sh <OrbSlamSwift folder> <compiler command> <swiftc arguments without the port files>" >&2; exit 2
fi
HERE="$(cd "$(dirname "$0")" && pwd)"
PORT="$(cd "$1" && pwd)"; shift
# the compiler command: everything up to and including the first word "swiftc"
PRE=()
while [ $# -gt 0 ]; do PRE+=("$1"); w="$1"; shift; [ "${w##*/}" = swiftc ] && break; done
w="${PRE[${#PRE[@]}-1]}"; [ "${w##*/}" = swiftc ] || { echo "portswiftc.sh: no swiftc in the command" >&2; exit 2; }
ARGS=("$@")
# the plain port has no OrbSlamOptions.apply(_:): add the check-only shim (header)
grep -q "func apply(_" "$PORT/OrbSlamOptions.swift" 2>/dev/null || ARGS+=("$HERE/../plainport_shims/OrbSlamOptionsApply.swift")

old_build() {   # the port's files in front of the first .swift argument
  local a out=() done=0
  for a in ${ARGS[@]+"${ARGS[@]}"}; do
    if [ $done = 0 ] && [[ "$a" == *.swift ]]; then out+=("$PORT"/*.swift); done=1; fi
    out+=("$a")
  done
  [ $done = 1 ] || out+=("$PORT"/*.swift)
  "${PRE[@]}" "${out[@]}"
}
OUTFILE=""; for ((i = 0; i < ${#ARGS[@]}; i++)); do [ "${ARGS[$i]}" = -o ] && OUTFILE="${ARGS[$((i+1))]:-}"; done
timelog() { [ -n "${OSS_PORTLIB_TIMELOG:-}" ] && echo "lib=${1}s compile=${2}s mode=$3 out=$OUTFILE" >> "$OSS_PORTLIB_TIMELOG"; return 0; }
T0=$(date +%s)
if [ "${OSS_PORTLIB:-1}" = 0 ]; then old_build; rc=$?; timelog 0 $(( $(date +%s) - T0 )) old; exit $rc; fi

# ---- 1. the library variant
LIBFLAGS=()
n=${#ARGS[@]}; i=0
while [ $i -lt $n ]; do
  a="${ARGS[$i]}"
  case "$a" in
    -O|-Onone|-Osize|-Ounchecked|-wmo|-whole-module-optimization|-no-whole-module-optimization|-g|-gnone|-gline-tables-only|-sanitize=*|-D?*)
      LIBFLAGS+=("$a") ;;
    -swift-version|-target|-sdk|-D)
      LIBFLAGS+=("$a" "${ARGS[$((i+1))]}"); i=$((i+1)) ;;
    -o|-I|-L|-F|-framework|-Xlinker|-Xcc|-Xfrontend|-module-name|-emit-module-path)
      i=$((i+1)) ;;   # an option with a value that is not for the library
  esac
  i=$((i+1))
done
LIB="$(bash "$HERE/portlib.sh" "$PORT" ${LIBFLAGS[@]+"${LIBFLAGS[@]}"})"; rc=$?
if [ $rc = 3 ]; then echo "portswiftc.sh: compiling the old way (port + check files in one module)" >&2; old_build; exit $?; fi
[ $rc = 0 ] || exit $rc
T1=$(date +%s)

# ---- 2. compile the check's files against the library and link it
"${PRE[@]}" ${ARGS[@]+"${ARGS[@]}"} -I "$LIB" -Xfrontend -testable-import-module -Xfrontend OrbSlamSwift \
  -Xlinker -force_load -Xlinker "$LIB/libOrbSlamSwift.a"
rc=$?
timelog $((T1 - T0)) $(( $(date +%s) - T1 )) "lib ${LIB##*/}"
exit $rc
