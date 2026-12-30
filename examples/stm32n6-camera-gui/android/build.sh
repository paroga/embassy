#!/bin/sh
# Build the Android app, target/android/camera-gui.apk, signed with the debug key:
#
#     android/build.sh [ABI...]          # arm64-v8a, unless given
#     adb install -r target/android/camera-gui.apk
#
# Needs the Android SDK (ANDROID_HOME, ~/Android/Sdk unless set) with a platform and the build
# tools, the NDK (ANDROID_NDK_HOME), a JDK, cargo-ndk, and the Rust target of each ABI, e.g.
# `rustup target add aarch64-linux-android`.
set -eu
cd "$(dirname "$0")/.."

: "${ANDROID_NDK_HOME:?is not set}"
sdk=${ANDROID_HOME:-$HOME/Android/Sdk}
tools=$(ls -d "$sdk"/build-tools/* | sort -V | tail -n 1)
platform=$(ls -d "$sdk"/platforms/android-* | sort -V | tail -n 1)/android.jar
out=target/android
key=$HOME/.android/debug.keystore
[ $# -gt 0 ] || set -- arm64-v8a

rm -rf "$out"
mkdir -p "$out/apk" "$out/classes"

targets=
for abi; do
    targets="$targets -t $abi"
done
# shellcheck disable=SC2086
cargo ndk $targets -P 26 -o "$out/apk/lib" build --release --lib
"$ANDROID_NDK_HOME"/toolchains/llvm/prebuilt/*/bin/llvm-strip "$out"/apk/lib/*/*.so

javac -nowarn --release 11 -cp "$platform" -d "$out/classes" android/java/dev/embassy/n6camera/*.java
"$tools/d8" --release --min-api 26 --lib "$platform" --output "$out/apk" \
    $(find "$out/classes" -name '*.class')

"$tools/aapt2" compile --dir android/res -o "$out/res.zip"
"$tools/aapt2" link -o "$out/unaligned.apk" "$out/res.zip" -I "$platform" --manifest android/AndroidManifest.xml
(cd "$out/apk" && jar -uMf ../unaligned.apk classes.dex lib)
"$tools/zipalign" -f -P 16 4 "$out/unaligned.apk" "$out/aligned.apk"

if [ ! -e "$key" ]; then
    mkdir -p "$(dirname "$key")"
    keytool -genkeypair -keystore "$key" -storepass android -keypass android -alias androiddebugkey \
        -dname "CN=Android Debug,O=Android,C=US" -keyalg RSA -validity 10000
fi
"$tools/apksigner" sign --ks "$key" --ks-pass pass:android --out "$out/camera-gui.apk" "$out/aligned.apk"
echo "$out/camera-gui.apk"
