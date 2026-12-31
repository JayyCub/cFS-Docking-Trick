// SPDX-License-Identifier: Apache-2.0
// Colours for the ISS model. The GLB gives all its materials the same grey
// (only the normal maps differ), but it has one material per module or kind of
// part, so each gets a finish here by name, and NASA's own colour texture where
// there is one (assets/iss, made by tools/iss_textures.py). Without a texture,
// or until it has loaded, the finish's flat colour shows, with a faint
// panel-to-panel tint worked out from position in the shader. The geometry is
// untouched. The model has no solar arrays, radiators or main truss to colour.

import * as THREE from 'three';

// name: [sRGB colour, roughness, metalness, panel tint amount]
export const ISS_FINISH = {
  'USLab': [0xd6d6d0, 0.55, 0.25, 0.16],
  'Node 1': [0xc9cac6, 0.55, 0.30, 0.16],
  'Node 2_3': [0xd9dadb, 0.55, 0.25, 0.16],
  'Airlock': [0xbfc1bd, 0.55, 0.30, 0.14],
  'Columbus': [0xded9cb, 0.62, 0.15, 0.13],
  'JEM_PM': [0xcbc7b9, 0.50, 0.35, 0.15],
  'JEM_PS': [0xd2cfc4, 0.55, 0.30, 0.13],
  'PMM': [0xd8d3c2, 0.60, 0.20, 0.15],
  'PMA.002': [0x9da1a6, 0.48, 0.55, 0.14],
  'Node.Cupola': [0x858b94, 0.40, 0.65, 0.08],
  'BEAM.001': [0xe0e0dc, 0.85, 0.00, 0.06],
  'BishopMaterial': [0xc4c8cc, 0.38, 0.60, 0.10],
  'MLI.Generic': [0xbcae8c, 0.60, 0.35, 0.18],          // blankets
  'Truss': [0x8b9097, 0.45, 0.75, 0.08],                // struts, booms, antennas
  'ELC_Base': [0x9fa2a6, 0.50, 0.55, 0.10],             // handrails and small fittings everywhere
  'ColKa': [0xe6e6e4, 0.50, 0.05, 0],
  'JEM_EF_Diffuse': [0x969ba2, 0.50, 0.50, 0],
  'Zarya': [0x8f8a78, 0.60, 0.30, 0],
  'Columbus.Payloads_01': [0xb8924c, 0.40, 0.80, 0.20], // gold foil
  'ArgUS_2-1': [0xbe9748, 0.38, 0.80, 0.18],
  'STP-H11': [0x5d626b, 0.50, 0.50, 0.25],
};

// name: texture in assets/iss. The rest have none that fits: NASA's model has no
// ArgUS or STP-H11, its blankets are plain, and the GLB's ELC_Base has no
// texture coordinates.
export const ISS_MAPS = {
  'USLab': 'uslab', 'Node 1': 'node1', 'Node 2_3': 'node2_3', 'Airlock': 'airlock', 'Columbus': 'columbus',
  'JEM_PM': 'jem_pm', 'JEM_PS': 'jem_ps', 'PMM': 'pmm', 'PMA.002': 'pma', 'Node.Cupola': 'cupola',
  'BEAM.001': 'beam', 'BishopMaterial': 'bishop', 'Truss': 'truss', 'ColKa': 'colka', 'JEM_EF_Diffuse': 'jem_ef',
  'Zarya': 'zarya', 'Columbus.Payloads_01': 'columbus_payloads',
};
const MAP_GAIN = 1.35;     // the textures are painted darker than sunlit shielding

const CELL = 0.85;    // m, shielding panel size

// Multiply the base colour by a per-panel tint. Position is taken in the
// mesh's own frame (in metres), so the pattern stays put on the hull.
export function tintPanels(shader, scale, amount) {
  shader.uniforms.uPanelScale = { value: scale / CELL };
  shader.uniforms.uPanelTint = { value: amount };
  shader.vertexShader = shader.vertexShader
    .replace('#include <common>', '#include <common>\nuniform float uPanelScale;\nvarying vec3 vPanel;')
    .replace('#include <begin_vertex>', '#include <begin_vertex>\nvPanel = position * uPanelScale + 0.17;');
  shader.fragmentShader = shader.fragmentShader
    .replace('#include <common>', '#include <common>\nuniform float uPanelTint;\nvarying vec3 vPanel;')
    .replace('#include <color_fragment>', `#include <color_fragment>
      {
        vec3 cell = mod(floor(vPanel), 64.0);
        float r = fract(sin(dot(cell, vec3(12.9898, 78.233, 37.719))) * 43758.5453);
        diffuseColor.rgb *= 1.0 + uPanelTint * (r - 0.6);
      }`);
}

export function paintIss(model, base = 'assets/iss/') {
  model.updateMatrixWorld(true);
  const loader = new THREE.TextureLoader();
  model.traverse((o) => {
    if (!o.isMesh) return;
    const m = o.material, finish = ISS_FINISH[m.name];
    if (!finish) return;
    const [color, roughness, metalness, tint] = finish;
    m.color.setHex(color);
    m.roughness = roughness;
    m.metalness = metalness;
    if (tint) {
      // metres per mesh unit (the model's positions are quantised)
      const e = o.matrixWorld.elements, scale = Math.hypot(e[0], e[1], e[2]);
      m.onBeforeCompile = (shader) => tintPanels(shader, scale, tint);
      m.customProgramCacheKey = () => 'iss-panels';
    }
    m.needsUpdate = true;
    if (ISS_MAPS[m.name]) {
      loader.load(`${base}${ISS_MAPS[m.name]}.webp`, (map) => {
        map.colorSpace = THREE.SRGBColorSpace;
        map.flipY = false;                          // glTF texture coordinates
        map.wrapS = map.wrapT = THREE.RepeatWrapping;
        map.anisotropy = 8;
        m.map = map;
        m.color.setScalar(MAP_GAIN);
        m.needsUpdate = true;
      }, undefined, () => console.warn('no ISS texture, keeping the flat colour:', m.name));
    }
  });
}
