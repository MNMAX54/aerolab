#!/bin/sh
# Compile AéroLab et fabrique dist/AeroLab.app (macOS). Usage : scripts/empaqueter.sh
set -eu
cd "$(dirname "$0")/.."
PATH="$HOME/.cargo/bin:$PATH"
export MACOSX_DEPLOYMENT_TARGET=12.0
cargo build --release -p aerolab
bin="${CARGO_TARGET_DIR:-target}/release/aerolab"
version=$(sed -n 's/^version = "\(.*\)"/\1/p' Cargo.toml | head -1)
app=dist/AeroLab.app
rm -rf "$app"
mkdir -p "$app/Contents/MacOS" "$app/Contents/Resources"
cp "$bin" "$app/Contents/MacOS/aerolab"
if [ -f assets/icone.png ]; then
    set_dir=$(mktemp -d)/AeroLab.iconset
    mkdir -p "$set_dir"
    for s in 16 32 128 256 512; do
        sips -z $s $s assets/icone.png --out "$set_dir/icon_${s}x${s}.png" >/dev/null
        sips -z $((s * 2)) $((s * 2)) assets/icone.png --out "$set_dir/icon_${s}x${s}@2x.png" >/dev/null
    done
    iconutil -c icns "$set_dir" -o "$app/Contents/Resources/AeroLab.icns"
fi
cat > "$app/Contents/Info.plist" <<PLIST
<?xml version="1.0" encoding="UTF-8"?>
<!DOCTYPE plist PUBLIC "-//Apple//DTD PLIST 1.0//EN" "http://www.apple.com/DTDs/PropertyList-1.0.dtd">
<plist version="1.0"><dict>
  <key>CFBundleName</key><string>AéroLab</string>
  <key>CFBundleDisplayName</key><string>AéroLab</string>
  <key>CFBundleIdentifier</key><string>local.aerolab</string>
  <key>CFBundleExecutable</key><string>aerolab</string>
  <key>CFBundleIconFile</key><string>AeroLab</string>
  <key>CFBundlePackageType</key><string>APPL</string>
  <key>CFBundleShortVersionString</key><string>$version</string>
  <key>CFBundleVersion</key><string>$version</string>
  <key>LSMinimumSystemVersion</key><string>12.0</string>
  <key>NSHighResolutionCapable</key><true/>
  <key>CFBundleDevelopmentRegion</key><string>fr</string>
</dict></plist>
PLIST
shasum -a 256 "$bin" | cut -c1-12 > "$app/Contents/Resources/BUILD"
# signature locale : sans elle, macOS refuse de lancer une application copiée
codesign --force -s - "$app"
# archive pour le skill Claude, qui installe l'application tout seul
rm -f skill/aerolab/AeroLab.zip
ditto -c -k --keepParent "$app" skill/aerolab/AeroLab.zip
cp "$app/Contents/Resources/BUILD" skill/aerolab/VERSION
rm -f dist/aerolab-skill.zip
ditto -c -k --keepParent skill/aerolab dist/aerolab-skill.zip
echo "Prêt : $app, dist/aerolab-skill.zip"
