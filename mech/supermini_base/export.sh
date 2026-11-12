#!/bin/sh
# Headless export. STL and SVG need no X display; PNG would need xvfb.
#
# Preferred: openscad from PATH (apt install openscad). Fallback: a build
# unpacked under ~/.local/opt/openscad-2021.01, used only when PATH has none.
set -eu
cd "$(dirname "$0")"

LOCAL_OPENSCAD="$HOME/.local/opt/openscad-2021.01/usr/bin/openscad"
if [ -z "${OPENSCAD:-}" ]; then
    if command -v openscad >/dev/null 2>&1; then
        OPENSCAD=openscad
    elif [ -x "$LOCAL_OPENSCAD" ]; then
        OPENSCAD="$LOCAL_OPENSCAD"
        LD_LIBRARY_PATH="$(find "$HOME/.local/opt/openscad-2021.01" -name '*.so*' -printf '%h\n' | sort -u | tr '\n' ':')${LD_LIBRARY_PATH:+$LD_LIBRARY_PATH}"
        export LD_LIBRARY_PATH
    else
        OPENSCAD=openscad
    fi
fi

mkdir -p out
"$OPENSCAD" -o out/plate.stl plate.scad
"$OPENSCAD" -o out/top.svg   views_top.scad
"$OPENSCAD" -o out/side.svg  views_side.scad
ls -l out
