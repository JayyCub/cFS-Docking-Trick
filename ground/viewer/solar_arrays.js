// SPDX-License-Identifier: Apache-2.0
// Turns the station's solar arrays to the Sun as the real ones do: the outer
// truss on each side rolls about the truss (alpha joint, once an orbit), and
// each wing turns about its own mast (beta joint). iss_outer.glb has the joints
// as nodes alpha_port, alpha_starboard and beta_<wing>. For looks only: the sim
// has no arrays.
//
// Model frame: +X forward, +Y zenith, +Z starboard along the truss. At zero
// angles the masts lie along X and the cells face inboard, along the truss.

// The Sun's direction [x, y, z] in the model frame -> the joint angles, rad, that
// point the cells of each side's wings straight at it.
export function arrayAngles([x, y, z]) {
  const aim = (inboard) => {                        // the cells' direction at rest, +1 or -1 along Z
    const s = [x * inboard, y * inboard, z * inboard];
    return { alpha: Math.atan2(s[0], -s[1]), beta: Math.atan2(Math.hypot(s[0], s[1]), s[2]) };
  };
  return { port: aim(1), starboard: aim(-1) };
}

// { point(sunInModelFrame) } for a loaded iss_outer.glb.
export function buildArrays(model) {
  const sides = ['port', 'starboard'].map((side) => {
    const alpha = model.getObjectByName(`alpha_${side}`);
    return { side, alpha, betas: alpha.children.filter((c) => c.name.startsWith('beta_')) };
  });
  return {
    point(sun) {
      const angles = arrayAngles(sun);
      for (const { side, alpha, betas } of sides) {
        alpha.rotation.z = angles[side].alpha;
        for (const b of betas) b.rotation.x = angles[side].beta;
      }
    },
  };
}
