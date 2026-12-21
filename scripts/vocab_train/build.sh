#!/bin/bash
# build.sh <out binary>: vocab_train, the place vocabulary's training (PhoneVIO/OurVIO/PlaceVocabulary.swift).
set -euo pipefail
H="$(cd "$(dirname "$0")" && pwd)"
bash "$H/../our_vio_build.sh" "${1:-$H/vocab_train}" "$H/main.swift"
