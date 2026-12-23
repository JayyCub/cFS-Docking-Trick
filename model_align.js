// SPDX-License-Identifier: Apache-2.0
// How the ISS glTF model sits in the ISS structural frame. (Dragon needs no
// entry: crew_dragon.js builds it in Dragon structural coordinates.)
//
// Each entry maps model (glTF) coordinates to the vehicle's structural frame:
//     p_struct = scale * R * p_model + t
// R is given as rows. The structural frames are defined in
// sim/SIM_rpod/Modified_data/geometry.py.
//
// The ISS model is the US pressurized segment only (no truss, arrays or
// Russian segment): model +X forward, +Y zenith, +Z starboard, origin near the
// IDA-2 face. It is placed so its forward docking face (model (0.887, 0, 0),
// found by inspection) sits exactly on the sim's ISS port.
export const ALIGN = {
  iss: {
    url: 'assets/iss.glb',
    // ISS structural (X fwd, Y starboard, Z nadir) = (x_m, z_m, -y_m)
    R: [[1, 0, 0], [0, 0, 1], [0, -1, 0]],
    scale: 1.0,
    // ISS_PORT_POS (14.8, 0, 4.5) minus R * (0.887, 0, 0)
    t: [13.913, 0, 4.5],
  },
};
