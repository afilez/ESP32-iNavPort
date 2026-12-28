#!/bin/sh
# Headless export. STL and SVG need no X display; PNG would need xvfb.
#
# OpenSCAD is taken from the OPENSCAD environment variable when set,
# otherwise from PATH (apt install openscad).
set -eu
cd "$(dirname "$0")"

if [ -z "${OPENSCAD:-}" ]; then
    OPENSCAD=openscad
fi

mkdir -p out
"$OPENSCAD" -o out/plate.stl plate.scad
"$OPENSCAD" -o out/top.svg   views_top.scad
"$OPENSCAD" -o out/side.svg  views_side.scad
ls -l out
