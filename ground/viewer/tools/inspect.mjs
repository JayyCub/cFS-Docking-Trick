// SPDX-License-Identifier: Apache-2.0
import { NodeIO } from '@gltf-transform/core';
import { ALL_EXTENSIONS } from '@gltf-transform/extensions';
import { MeshoptDecoder } from 'meshoptimizer';
import { getBounds } from '@gltf-transform/core';
const io = new NodeIO().registerExtensions(ALL_EXTENSIONS).registerDependencies({ 'meshopt.decoder': MeshoptDecoder });
await MeshoptDecoder.ready;
const doc = await io.read(process.argv[2]);
const root = doc.getRoot();
const scene = root.listScenes()[0];
const b = getBounds(scene);
console.log('scene bbox min', b.min.map(v=>v.toFixed(3)), 'max', b.max.map(v=>v.toFixed(3)));
const show = (n, d) => { if (d > Number(process.argv[3]||2)) return;
  const t=n.getTranslation(), r=n.getRotation(), s=n.getScale();
  const nb = n.getMesh() || n.listChildren().length ? getBounds(n) : null;
  console.log(' '.repeat(d*2)+n.getName(), 't',t.map(v=>+v.toFixed(3)),'r',r.map(v=>+v.toFixed(3)),'s',s.map(v=>+v.toFixed(3)), nb? 'bb '+nb.min.map(v=>v.toFixed(2))+' / '+nb.max.map(v=>v.toFixed(2)):'');
  n.listChildren().forEach(c=>show(c,d+1)); };
scene.listChildren().forEach(n=>show(n,0));
