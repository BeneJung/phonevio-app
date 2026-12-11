#!/bin/bash
# Builds PhoneVIO and installs it on an iPhone connected to this Mac by cable or, if none is, over
# Wi-Fi (paired once in Xcode, unlocked, on the same network), signed with the team set in Xcode.
#
#   scripts/install_on_iphone.sh                      # full app, with ORB-SLAM3 (needs vocabulary/ORBvoc.bin)
#   scripts/install_on_iphone.sh --without-orbslam3   # as in the App Store (configuration Store, docs/APP_STORE.md)
#   DEVICE=<udid or name> scripts/install_on_iphone.sh   # when more than one iPhone is connected
#
# The two variants have different bundle identifiers (io.github.benejung.phonevio and
# benejung.phonevio), so both can be on the phone at once, each with its own recordings.
set -euo pipefail
cd "$(dirname "$0")/.."

CONFIG=Release
if [[ "${1:-}" == "--without-orbslam3" ]]; then CONFIG=Store; fi
if [[ "$CONFIG" == Release && ! -f vocabulary/ORBvoc.bin ]]; then
  echo "vocabulary/ORBvoc.bin is missing: run scripts/make_vocabulary/build.sh first, or use --without-orbslam3." >&2
  exit 1
fi

if [[ -z "${DEVICE:-}" ]]; then
  # A paired iPhone, by cable or over Wi-Fi: by cable first, then one whose network link is up,
  # then one paired over Wi-Fi whose link is down now (devicectl wakes it; it must be unlocked
  # and on the same network as this Mac).
  JSON=$(mktemp)
  xcrun devicectl list devices --json-output "$JSON" >/dev/null
  PICK=$(python3 -c "
import json,sys
d=json.load(open(sys.argv[1]))['result']['devices']
def rank(x):
    c=x.get('connectionProperties',{})
    if c.get('tunnelState')=='unavailable': return None
    wired=c.get('transportType')=='wired'
    up=c.get('tunnelState')=='connected'
    return 0 if wired else 1 if up else 2
ok=[(rank(x),x) for x in d if x.get('hardwareProperties',{}).get('reality')=='physical'
    and x.get('hardwareProperties',{}).get('platform')=='iOS'
    and x.get('connectionProperties',{}).get('pairingState')=='paired']
ok=sorted([(r,x) for r,x in ok if r is not None], key=lambda t:t[0])
if ok:
    r,x=ok[0]
    how=['by cable','over Wi-Fi','over Wi-Fi (waking it)'][r]
    print(x['hardwareProperties']['udid']+' '+x.get('deviceProperties',{}).get('name','iPhone')+' '+how)
" "$JSON")
  rm -f "$JSON"
  if [[ -z "$PICK" ]]; then
    echo "No iPhone found: plug it in, or unlock it on the same Wi-Fi as this Mac (paired once in Xcode > Devices with 'Connect via network'), and try again." >&2
    exit 1
  fi
  DEVICE=${PICK%% *}
  echo "Using ${PICK#* }"
fi

BUILD="${PHONEVIO_BUILD_DIR:-${TMPDIR:-/tmp}/phonevio-install}"
echo "Building PhoneVIO ($CONFIG) for $DEVICE in $BUILD ..."
xcodebuild -project PhoneVIO.xcodeproj -scheme PhoneVIO -configuration "$CONFIG" \
  -destination "id=$DEVICE" -derivedDataPath "$BUILD" -allowProvisioningUpdates -quiet build
APP="$BUILD/Build/Products/$CONFIG-iphoneos/PhoneVIO.app"
echo "Installing $APP ..."
xcrun devicectl device install app --device "$DEVICE" "$APP"
echo "Done. Open PhoneVIO on the phone (first time: Settings > General > VPN & Device Management, trust the developer)."
