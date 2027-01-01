#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""
Make the ISS model's colour textures, ground/viewer/assets/iss/*.webp, from
NASA's own ISS model (3D Resources, "International Space Station (ISS) (D)
(IGOAL)", 96 MB). assets/iss.glb was converted from a copy that had lost them;
its materials and texture coordinates are the same. Needs cwebp.

    ground/viewer/tools/iss_textures.py [--glb already_downloaded.glb]
"""

import argparse
import json
import struct
import subprocess
import tempfile
import urllib.request
from pathlib import Path

OUT = Path(__file__).resolve().parent.parent / "assets" / "iss"
URL = ("https://raw.githubusercontent.com/nasa/NASA-3D-Resources/master/3D%20Models/"
       "International%20Space%20Station%20(ISS)%20(D)%20(IGOAL)/International%20Space%20Station%20(ISS).glb")
# image name in NASA's model -> file name here (iss_materials.js says which material wears it)
IMAGES = {
    "Airlock_Diffuse": "airlock", "BEAM_Diffuse": "beam", "Bishop_Diffuse": "bishop", "ColKa_Diffuse": "colka",
    "Columbus_Diff": "columbus", "Columbus_Payloads_01_Diffuse": "columbus_payloads", "Cupola_Diffuse": "cupola",
    "JEM_EF_Diffuse": "jem_ef", "JEM_PM_Diffuse": "jem_pm", "JEM_PS_Diffuse": "jem_ps", "Node1_Diffuse": "node1",
    "Node2_Node3_Diffuse": "node2_3", "PMA_Diffuse2": "pma", "PMM_Diffuse": "pmm", "Truss_Diffuse": "truss",
    "USLab_diffuse": "uslab", "Zarya_Diffuse": "zarya",
    # worn only by the outer parts (assets/iss_outer.glb)
    "Zvezda_Diffuse": "zvezda", "MLM_Diffuse": "mlm", "MRM1_Diffuse": "mrm1", "MRM2_Diffuse": "mrm2",
    "Russian Docking Module_Diffuse": "docking_module", "IROSA_Diffuse": "irosa", "ELC_Base": "elc_base",
    "ELC_Payloads_01_Diffuse": "elc_payloads_1", "ELC_Payloads_02_Diffuse": "elc_payloads_2",
    "ELC_Payloads_03_Diffuse": "elc_payloads_3", "ELC_Payloads_04_Diffuse": "elc_payloads_4",
}
HALF = {"mrm1", "mrm2", "docking_module", "elc_payloads_1", "elc_payloads_2", "elc_payloads_3", "elc_payloads_4"}
CUTOUT = {"elc_base"}       # its transparent areas are holes in lattice plates


def png_images(glb):
    """{name: PNG bytes} of the images embedded in a GLB."""
    size = struct.unpack_from("<I", glb, 12)[0]
    doc, start = json.loads(glb[20:20 + size]), 28 + size
    found = {}
    for image in doc["images"]:
        if image.get("mimeType") == "image/png":
            view = doc["bufferViews"][image["bufferView"]]
            at = start + view.get("byteOffset", 0)
            found.setdefault(image["name"], glb[at:at + view["byteLength"]])
    return found


def main():
    ap = argparse.ArgumentParser(description=__doc__.strip(), formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--glb", type=Path, help="NASA's model, if already downloaded")
    args = ap.parse_args()
    if args.glb:
        glb = args.glb.read_bytes()
    else:
        with urllib.request.urlopen(URL, timeout=60) as reply:
            glb = reply.read()
    images = png_images(glb)
    OUT.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory() as tmp:
        png = Path(tmp) / "image.png"
        for name, short in IMAGES.items():
            png.write_bytes(images[name])
            width = "512" if short in HALF else "1024"
            # elsewhere the transparent areas are unused: grey, so no dark edges bleed in
            alpha = [] if short in CUTOUT else ["-blend_alpha", "0x999999"]
            subprocess.run(["cwebp", "-quiet", "-q", "85", "-resize", width, width, *alpha,
                            str(png), "-o", str(OUT / (short + ".webp"))], check=True)
    print("%d textures, %d kB" % (len(IMAGES), sum(p.stat().st_size for p in OUT.glob("*.webp")) // 1000))


if __name__ == "__main__":
    main()
