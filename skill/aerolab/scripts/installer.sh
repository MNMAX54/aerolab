#!/bin/sh
# Installe ou met à jour ~/Applications/AeroLab.app depuis l'archive du skill.
set -eu
ici=$(cd "$(dirname "$0")/.." && pwd)
app="$HOME/Applications/AeroLab.app"
[ "$(uname -sm)" = "Darwin arm64" ] || { echo "AéroLab n'est fourni que pour les Mac Apple Silicon."; exit 1; }
voulu=$(cat "$ici/VERSION")
if [ ! -x "$app/Contents/MacOS/aerolab" ] || [ "$(cat "$app/Contents/Resources/BUILD" 2>/dev/null)" != "$voulu" ]; then
    mkdir -p "$HOME/Applications"
    rm -rf "$app"
    ditto -x -k "$ici/AeroLab.zip" "$HOME/Applications"
    echo "AéroLab installé."
fi
"$app/Contents/MacOS/aerolab" --version
echo "$app/Contents/MacOS/aerolab"
