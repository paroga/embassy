#!/bin/sh
# Called by Xcode, see project.yml: builds the executable of the app, which Xcode signs.
set -eu
cd "$(dirname "$0")/.."
export PATH="$HOME/.cargo/bin:$PATH"

case $PLATFORM_NAME in
    iphoneos) target=aarch64-apple-ios ;;
    iphonesimulator) target=aarch64-apple-ios-sim ;;
    *) echo "error: no Rust target for $PLATFORM_NAME" >&2; exit 1 ;;
esac

# Xcode's points to the SDK of iOS, for the build scripts too, which run on the Mac: rustc and
# cc find the right one of each.
unset SDKROOT

# Always optimized: the decoder is too slow otherwise.
cargo build --release --bin stm32n6-camera-gui --target "$target"
mkdir -p "$(dirname "$TARGET_BUILD_DIR/$EXECUTABLE_PATH")"
cp "target/$target/release/stm32n6-camera-gui" "$TARGET_BUILD_DIR/$EXECUTABLE_PATH"
