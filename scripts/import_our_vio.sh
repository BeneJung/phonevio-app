#!/bin/bash
# import_our_vio.sh <folder with the method's Swift sources: <package>/Sources/<Name>> [<destination>]
#
# Our VIO, our own visual-inertial odometry, is written in its own source tree; the app takes a plain copy of
# its Swift files, compiled into the app targets like any other app file (StrayScanner/OurVIO/, in the Xcode
# project's group OurVIO). This script makes that copy:
#   1. removes the *.swift files of <destination> (default: StrayScanner/OurVIO next to this folder), so that a
#      file the source no longer has goes too;
#   2. copies every <folder>/*.swift into it, with the names of the source mapped to the app's: in comments and
#      strings the source's name becomes "Our VIO", in identifiers its prefix becomes OurVIO (e.g. ...Frame ->
#      OurVIOFrame), in lower-case paths our_vio; lines that import the source as a module are dropped.
#      '#if SWIFT_PACKAGE' branches stay as they are: the app does not define SWIFT_PACKAGE, so they are inert;
#   3. compares the point tracker's Metal kernels of the source (<folder>/Resources/Tracker.metal) with the app's
#      copy in StrayScanner/Shaders/Shaders.metal (check_metal_copy.sh). The app compiles the kernels with its
#      renderer's shaders into its default library, so they are not copied; a difference is reported (exit 1)
#      and must be carried over by hand.
# A new or removed file must also be added to or removed from the Xcode project (targets PhoneVIO and
# PhoneVIO debug) by hand. Prints the files copied.
set -euo pipefail
if [ $# -lt 1 ]; then echo "usage: import_our_vio.sh <folder with the Swift sources> [<destination>]"; exit 2; fi
H="$(cd "$(dirname "$0")" && pwd)"
SRC="$(cd "$1" && pwd)"
DST="${2:-$H/../StrayScanner/OurVIO}"
mkdir -p "$DST"
DST="$(cd "$DST" && pwd)"
ls "$SRC"/*.swift > /dev/null

# The source's own name is its module folder's name (<package>/Sources/<Name>), so that this file
# does not carry it: as written there, capitalised (identifier prefixes) and in lower case (paths).
N_UP="$(basename "$SRC")"
N_LOW="$(printf '%s' "$N_UP" | tr '[:upper:]' '[:lower:]')"
N_CAP="$(printf '%s' "${N_UP:0:1}" | tr '[:lower:]' '[:upper:]')${N_LOW:1}"
MAP=(-e "/^[[:space:]]*import[[:space:]]\{1,\}${N_UP}[[:space:]]*\$/d"
     -e "s/${N_UP}/Our VIO/g" -e "s/${N_CAP}/OurVIO/g" -e "s/${N_LOW}/our_vio/g")

rm -f "$DST"/*.swift
for f in "$SRC"/*.swift; do
  sed "${MAP[@]}" "$f" > "$DST/$(basename "$f" | sed -e "s/${N_CAP}/OurVIO/g")"
done
if grep -l -i "$N_LOW" "$DST"/*.swift; then echo "the source's name is left in the files above"; exit 1; fi
echo "copied $(ls "$DST"/*.swift | wc -l | tr -d ' ') files from $SRC to $DST:"
(cd "$DST" && ls *.swift)

if [ -f "$SRC/Resources/Tracker.metal" ]; then bash "$H/check_metal_copy.sh" "$SRC/Resources/Tracker.metal"; fi
