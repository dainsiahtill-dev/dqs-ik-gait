// UTF-8. Standalone benchmark for compiled `@monster-world/dqs-ik-gait` dist artifact.
import { performance } from 'node:perf_hooks';
import { BufferAttribute, BufferGeometry, Matrix4, Quaternion, Vector3 } from 'three';
import {
  CentripetalSpline,
  DualQuaternion,
  SecondOrderVector3,
  skinBufferGeometryDualQuaternion,
  solveFABRIK,
  solveTwoBoneIK,
} from './dist/index.js';

// 1. DQS 10,000-vertex skinning benchmark
const V = 10_000;
const pos = new Float32Array(V * 3);
const norm = new Float32Array(V * 3);
const si = new Uint16Array(V * 4);
const sw = new Float32Array(V * 4);
for (let i = 0; i < V; i++) {
  const t = i / V;
  pos[i * 3] = Math.cos(t * 20) * 0.25;
  pos[i * 3 + 1] = t * 2.0;
  pos[i * 3 + 2] = Math.sin(t * 20) * 0.25;
  norm[i * 3] = Math.cos(t * 20);
  norm[i * 3 + 2] = Math.sin(t * 20);
  si[i * 4] = 0; si[i * 4 + 1] = 1; si[i * 4 + 2] = 2; si[i * 4 + 3] = 3;
  sw[i * 4] = 0.4; sw[i * 4 + 1] = 0.3; sw[i * 4 + 2] = 0.2; sw[i * 4 + 3] = 0.1;
}
const geo = new BufferGeometry();
geo.setAttribute('position', new BufferAttribute(pos.slice(), 3));
geo.setAttribute('normal', new BufferAttribute(norm.slice(), 3));
geo.setAttribute('skinIndex', new BufferAttribute(si, 4));
geo.setAttribute('skinWeight', new BufferAttribute(sw, 4));

const boneDqs = [0, 1, 2, 3].map((k) =>
  DualQuaternion.fromMatrix4(
    new Matrix4().makeRotationY((k * Math.PI) / 3).setPosition(0, k * 0.2, 0),
  ),
);

// Warmup
for (let w = 0; w < 5; w++) skinBufferGeometryDualQuaternion(geo, pos, norm, boneDqs);
const PASSES = 40;
const t0 = performance.now();
for (let p = 0; p < PASSES; p++) skinBufferGeometryDualQuaternion(geo, pos, norm, boneDqs);
const dqsMs = (performance.now() - t0) / PASSES;

// 2. FABRIK 1,000 chains (6 joints each)
const chain = [0, 1, 2, 3, 4, 5].map((i) => new Vector3(0, i * 0.4, 0));
const target = new Vector3(0.9, 1.1, 0.7);
const t1 = performance.now();
for (let k = 0; k < 1000; k++) solveFABRIK(chain, target, { maxIterations: 12, maxConeAngles: [0.6, 0.6, 0.6, 0.6, 0.6] });
const fabrikUs = ((performance.now() - t1) * 1000) / 1000;

// 3. Analytical 2-Bone IK (10,000 solves)
const r = new Vector3(0, 1, 0), tg = new Vector3(0.2, 0.1, 0.3), pole = new Vector3(0, 0.5, 1);
const t2 = performance.now();
for (let k = 0; k < 10_000; k++) solveTwoBoneIK(r, tg, pole, 0.6, 0.6);
const twoBoneUs = ((performance.now() - t2) * 1000) / 10_000;

// 4. Second-Order Dynamics + Bishop Spline smoke
const spring = new SecondOrderVector3(3.0, 0.5, 0.4);
for (let k = 0; k < 1000; k++) spring.update(1 / 60, target);
const frames = new CentripetalSpline(chain).computeBishopFrames(32);

console.log(JSON.stringify({
  package: '@monster-world/dqs-ik-gait',
  dqs10kVerticesMs: Number(dqsMs.toFixed(3)),
  dqsVerticesPerMs: Math.round(V / dqsMs),
  fabrik6JointUs: Number(fabrikUs.toFixed(2)),
  twoBoneIkUs: Number(twoBoneUs.toFixed(3)),
  bishopFrameCount: frames.length,
}, null, 2));
