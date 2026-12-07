#!/bin/bash
# matrix.sh <binary> <recordings folder> <work dir> <tag> [replay options...]: run_one.sh on the eight recordings.
B="$1"; R="$2"; W="$3"; T="$4"; shift 4
H="$(cd "$(dirname "$0")" && pwd)"
for r in c4f26ee668 1b44435d50 9559250e9a 76f5cdbb01 5027634d8d 74f9907916 77140aa721 ae44866562; do
  "$H/run_one.sh" "$B" "$R/$r" "$W" "${T}_$r" "$@"
done
