#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# Make the viewer's Earth map, assets/earth.jpg, from NASA's Blue Marble Next
# Generation (July 2004, topography and bathymetry; 27 MB, 21600 x 10800).
# Needs curl and ImageMagick 7.
#   tools/earth_image.sh [width, default 8192]
set -euo pipefail
cd "$(dirname "$0")/.."
WIDTH="${1:-8192}"
URL=https://assets.science.nasa.gov/content/dam/science/esd/eo/images/bmng/bmng-topography-bathymetry/july/world.topo.bathy.200407.3x21600x10800.jpg
TMP="$(mktemp -d)"
trap 'rm -rf "$TMP"' EXIT
curl -fsSL -o "$TMP/source.jpg" "$URL"
magick "$TMP/source.jpg" -filter Lanczos -resize "${WIDTH}x$((WIDTH / 2))!" -strip \
    -sampling-factor 4:4:4 -interlace none -quality 88 assets/earth.jpg
ls -lh assets/earth.jpg
