# Third-party software and assets

This repository's own code is licensed under the Apache License 2.0 (see [LICENSE](LICENSE) and [NOTICE](NOTICE)). It uses the components below, each under its own licence.

## Included

| Component | Where | Licence | Notes |
|---|---|---|---|
| NASA cFE, OSAL, PSP | `fsw/cfe`, `fsw/osal`, `fsw/psp` (git submodules) | Apache-2.0 | Unmodified, pinned to the commits listed in `.gitmodules` / `git submodule status` |
| NASA cFS apps: CI_LAB, TO_LAB, SCH_LAB, CF, CS, DS, FM, HK, HS, LC, MD, MM, SC | `fsw/apps/<app>` (git submodules) | Apache-2.0 | Unmodified; configured through the mission tables in `fsw/rpod_defs` |
| NASA table tools: elf2cfetbl, tblCRCTool | `fsw/tools/` (git submodules) | Apache-2.0 | Unmodified, used at build time |
| cFS mission template (`sample_defs`) | `fsw/rpod_defs` | Apache-2.0 | Derived from nasa/cFS commit 7354bf0 and modified for this mission |
| three.js r172 | `ground/viewer/vendor/three` | MIT | Vendored build files; the licence is alongside them |
| ISS 3D model | `ground/viewer/assets/iss.glb` | NASA media usage guidelines | From NASA's 3D Resources collection (https://github.com/nasa/NASA-3D-Resources), converted to GLB and thinned. NASA does not endorse this project. |
| ISS truss, solar arrays, Russian segment and payloads | `ground/viewer/assets/iss_outer.glb` | NASA media usage guidelines | From the same collection, "International Space Station (ISS) (D) (IGOAL)", cut down by `ground/viewer/tools/build_station.mjs`. NASA does not endorse this project. |
| ISS colour textures | `ground/viewer/assets/iss/*.webp` | NASA media usage guidelines | From NASA's 3D Resources collection, "International Space Station (ISS) (D) (IGOAL)", extracted and reduced by `ground/viewer/tools/iss_textures.py`. They show the markings on the real modules, agency logos and flags included. NASA does not endorse this project. |
| NASA insignia on the Dragon model | `ground/viewer/nasa_insignia.js` | Not licensed: NASA's mark, 14 CFR 1221 | Artwork from nasa.gov, reduced by `ground/viewer/tools/nasa_insignia.py`. It shows the marking the real capsule wears and is no sign of endorsement. NASA's permission is needed to use it for other purposes; NASA does not endorse this project. |
| Earth map | `ground/viewer/assets/earth.jpg` | NASA media usage guidelines | Blue Marble Next Generation, July 2004 (NASA Earth Observatory, Reto Stöckli), reduced to 8192 × 4096 by `ground/viewer/tools/earth_image.sh`. NASA does not endorse this project. |

The Dragon model is this project's own work: `ground/viewer/crew_dragon.js` builds it in code from published dimensions and the simulation's geometry, with its proportions checked against NASA photographs. No mesh or image from them is included. It carries the US flag and the NASA insignia (above) where the real capsule does, and no SpaceX logos. This project is not affiliated with or endorsed by NASA or SpaceX.

## Required, not included

| Component | Licence | How it is used |
|---|---|---|
| NASA Trick (25.1+) | NASA Open Source Agreement 1.3 | Simulation executive; installed separately (see `docs/OPERATIONS.md`) |
| NASA JEOD (5.4+) | NASA Open Source Agreement 1.3 | Orbital and rigid-body dynamics models, with the gravity, ephemeris and atmosphere data it ships |
| Docker, Ubuntu 22.04 base image, GCC, CMake | their own licences | Build and run environment for the flight software |
