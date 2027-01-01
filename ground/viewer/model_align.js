// SPDX-License-Identifier: Apache-2.0
// How the ISS glTF model sits in the ISS structural frame. (Dragon needs no
// entry: crew_dragon.js builds it in Dragon structural coordinates.)
//
// Each entry maps model (glTF) coordinates to the vehicle's structural frame:
//     p_struct = scale * R * p_model + t
// R is given as rows. The structural frames are defined in
// sim/SIM_rpod/Modified_data/geometry.py.
//
// The ISS comes in two files in this one frame, iss.glb (the US pressurized
// segment) and iss_outer.glb (the rest): model +X forward, +Y zenith, +Z starboard, origin near the
// IDA-2 face. It is placed so its docking ring's face (the flat ring at model
// x = 0.686) sits exactly on the sim's ISS port. The guide petals reach 0.2 m
// further, to x = 0.887. tests/viewer/scene.test.mjs checks both.
export const ALIGN = {
  iss: {
    url: 'assets/iss.glb',
    // ISS structural (X fwd, Y starboard, Z nadir) = (x_m, z_m, -y_m)
    R: [[1, 0, 0], [0, 0, 1], [0, -1, 0]],
    scale: 1.0,
    // ISS_PORT_POS (14.8, 0, 4.5) minus R * (0.686, 0, 0)
    t: [14.114, 0, 4.5],
  },
};
