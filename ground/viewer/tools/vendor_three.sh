#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# Copy the few three.js files the viewer imports into viewer/vendor/three, so
# the page runs with no npm step or network access. Run after `npm install`.
set -euo pipefail
cd "$(dirname "$0")/.."
SRC=node_modules/three
DST=vendor/three
rm -rf "$DST"
mkdir -p "$DST/build" "$DST/addons/loaders" "$DST/addons/controls" "$DST/addons/libs" "$DST/addons/utils"
cp "$SRC/LICENSE" "$DST/"
cp "$SRC/build/three.module.js" "$SRC/build/three.core.js" "$DST/build/"
cp "$SRC/examples/jsm/loaders/GLTFLoader.js" "$DST/addons/loaders/"
cp "$SRC/examples/jsm/controls/OrbitControls.js" "$DST/addons/controls/"
cp "$SRC/examples/jsm/libs/meshopt_decoder.module.js" "$DST/addons/libs/"
cp "$SRC/examples/jsm/utils/BufferGeometryUtils.js" "$DST/addons/utils/"
grep '"version"' "$SRC/package.json" > "$DST/VERSION"
echo "vendored three.js $(cat "$DST/VERSION")"
