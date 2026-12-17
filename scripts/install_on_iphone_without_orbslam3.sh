#!/bin/bash
# PhoneVIO as in the App Store (without ORB-SLAM3) on a connected iPhone; see install_on_iphone.sh.
exec "$(dirname "$0")/install_on_iphone.sh" --without-orbslam3
