#!/usr/bin/env bash
# Build the Robot Controller app and install it on the Control Hub.
#
# Copies the APK to the hub first, then installs it from the hub's own storage.
# `./gradlew installDebug` / `adb install` stream the 80 MB APK during install,
# and our Control Hub drops off USB every time that happens; a plain push does not.
#
# Usage (from this folder):
#   ./deploy.sh              build + install + start the app
#   ./deploy.sh --no-build   install the APK that is already built
#
# If more than one device is connected, pick one first:
#   export ANDROID_SERIAL=008e3db9c2dd4db9      # USB
#   export ANDROID_SERIAL=192.168.43.1:5555     # Wi-Fi (adb connect 192.168.43.1:5555)
set -euo pipefail
cd "$(dirname "$0")"

export JAVA_HOME="${JAVA_HOME:-/Applications/Android Studio.app/Contents/jbr/Contents/Home}"
export ANDROID_HOME="${ANDROID_HOME:-$HOME/Library/Android/sdk}"
ADB="$ANDROID_HOME/platform-tools/adb"
APK=TeamCode/build/outputs/apk/debug/TeamCode-debug.apk
REMOTE=/data/local/tmp/rc.apk
PKG=com.qualcomm.ftcrobotcontroller

if [[ "${1:-}" != "--no-build" ]]; then
    echo "==> Building"
    ./gradlew assembleDebug -q
fi
[[ -f "$APK" ]] || { echo "No APK at $APK - run without --no-build"; exit 1; }

echo "==> Waiting for the Control Hub (up to 30 s)"
found=""
for _ in $(seq 1 30); do
    if "$ADB" get-state 2>/dev/null | grep -q device; then found=1; break; fi
    sleep 1
done
if [[ -z "$found" ]]; then
    echo "No hub found (or more than one: set ANDROID_SERIAL)."
    echo "Hub on battery? Replug USB, or on the hub's Wi-Fi: adb connect 192.168.43.1:5555"
    "$ADB" devices -l
    exit 1
fi
"$ADB" devices -l | tail -n +2

echo "==> Copying APK to the hub"
"$ADB" push "$APK" "$REMOTE"

echo "==> Installing"
OUT=$("$ADB" shell pm install -r "$REMOTE" 2>&1 || true)
"$ADB" shell rm -f "$REMOTE" || true
echo "$OUT"
if [[ "$OUT" == *INSTALL_FAILED_UPDATE_INCOMPATIBLE* ]]; then
    echo "The hub has an app signed elsewhere. Run: adb uninstall $PKG   then ./deploy.sh --no-build"
    exit 1
fi
[[ "$OUT" == *Success* ]] || exit 1

echo "==> Starting the Robot Controller app"
"$ADB" shell am start -n "$PKG/org.firstinspires.ftc.robotcontroller.internal.PermissionValidatorWrapper"
echo "Done. Re-select the OpMode on the Driver Station."
