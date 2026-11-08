#!/bin/sh
# Headless export. STL and SVG need no X display; PNG would need xvfb.
set -eu
cd "$(dirname "$0")"
OPENSCAD="${OPENSCAD:-openscad}"
mkdir -p out
"$OPENSCAD" -o out/plate.stl plate.scad
"$OPENSCAD" -o out/top.svg   views_top.scad
"$OPENSCAD" -o out/side.svg  views_side.scad
ls -l out
