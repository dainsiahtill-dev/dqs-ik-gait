import assert from 'node:assert/strict';
export async function verify({ page, values, range, select, capture }) {
  await range('twist', 180);
  let v = await values();
  assert.ok(v.lbs < 1e-6 && Math.abs(v.dqs - 0.59) < 1e-6);
  const gpu = await page.evaluate(async () => {
    const T = await import('three'),
      { enableDualQuaternionSkinning } = await import('@monster-world/dqs-ik-gait');
    const r = new T.WebGLRenderer({ antialias: false, preserveDrawingBuffer: true });
    r.setSize(300, 200);
    const s = new T.Scene(),
      cam = new T.OrthographicCamera(-1.5, 1.5, 1, -1, 0.01, 10);
    cam.position.z = 4;
    const bones = [new T.Bone(), new T.Bone()];
    s.add(...bones);
    s.updateMatrixWorld();
    const sk = new T.Skeleton(bones);
    const g = new T.CylinderGeometry(0.6, 0.6, 1.7, 64, 24);
    const n = g.attributes.position.count,
      ids = [],
      wt = [];
    for (let i = 0; i < n; i++) {
      const w = g.attributes.position.getY(i) / 1.7 + 0.5;
      ids.push(0, 1, 0, 0);
      wt.push(1 - w, w, 0, 0);
    }
    g.setAttribute('skinIndex', new T.Uint16BufferAttribute(ids, 4));
    g.setAttribute('skinWeight', new T.Float32BufferAttribute(wt, 4));
    for (const [i, x] of [-0.77, 0.77].entries()) {
      const m = new T.MeshBasicMaterial({ color: 0xffffff });
      const mesh = new T.SkinnedMesh(g, i ? enableDualQuaternionSkinning(m) : m);
      mesh.bindMode = 'detached';
      mesh.bind(sk, new T.Matrix4());
      mesh.position.x = x;
      mesh.frustumCulled = false;
      s.add(mesh);
    }
    const gl = r.getContext(),
      widths = {};
    for (const angle of [0, 90, 180]) {
      bones[1].rotation.y = (angle * Math.PI) / 180;
      r.render(s, cam);
      const line = new Uint8Array(1200);
      gl.readPixels(0, 100, 300, 1, gl.RGBA, gl.UNSIGNED_BYTE, line);
      widths[angle] = [0, 0];
      for (let x = 0; x < 300; x++) if (line[4 * x] > 180) widths[angle][x < 150 ? 0 : 1]++;
    }
    r.dispose();
    r.forceContextLoss();
    return widths;
  });
  assert.ok(gpu[0][0] > 115 && gpu[180][0] <= 3);
  assert.ok(Math.abs(gpu[0][1] - gpu[180][1]) <= 2);
  assert.ok(gpu[90][0] > 80 && gpu[90][0] < 90);
  await select('mode', 'screw');
  await range('fraction', 0.75);
  const screw = await values();
  assert.ok(Math.abs(screw.angle - 121.5) < 1e-5);
  await capture('screw');
  await select('mode', 'gait');
  await page.waitForFunction(() => window.lab.values.mode === 'gait');
  v = await values();
  assert.equal(v.legs, 6);
  assert.ok(v.ikError < 1e-5 && v.frames === 15);
  await capture('gait');
  return { gpuSilhouetteWidths: gpu, screw, gait: v };
}
