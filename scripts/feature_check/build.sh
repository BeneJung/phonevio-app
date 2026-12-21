#!/bin/bash
# build.sh <out binary>: feature_check, the tests of PhoneVIOTests/KeyframeFeaturesTests.swift and
# LocalMapSearchTests.swift on the Mac,
# with Our VIO's sources (../our_vio_build.sh) and a small stand-in for XCTest (shim.swift).
set -euo pipefail
H="$(cd "$(dirname "$0")" && pwd)"
OUT="${1:-$H/feature_check}"
TMP="$(mktemp -d)"
grep -v -e '^import XCTest' -e '^@testable import PhoneVIO' "$H/../../PhoneVIOTests/KeyframeFeaturesTests.swift" > "$TMP/KeyframeFeaturesTests.swift"
grep -v -e '^import XCTest' -e '^@testable import PhoneVIO' "$H/../../PhoneVIOTests/LocalMapSearchTests.swift" > "$TMP/LocalMapSearchTests.swift"
bash "$H/../our_vio_build.sh" "$OUT" "$H/shim.swift" "$TMP/KeyframeFeaturesTests.swift" "$TMP/LocalMapSearchTests.swift" "$H/main.swift"
rm -rf "$TMP"
