import { THREE as T, stage, state, range, select, metrics, caption, ready } from './stage.js';
import {
  enableDualQuaternionSkinning,
  DualQuaternion,
  skinVerticesDualQuaternion,
  solveTwoBoneIK,
  solveFABRIK,
  sampleGaitCycle,
  SecondOrderScalar,
  CentripetalSpline,
} from '@monster-world/dqs-ik-gait';
const { scene } = stage({ camera: [2.6, 1.6, 6.8], target: [0, -0.05, 0] });
const twist = new T.Group(),
  animal = new T.Group();
scene.add(twist, animal);
animal.visible = false;
let angle = 165,
  speed = 1,
  phase = 0,
  mode = 'twist';
const base = new T.Bone(),
  end = new T.Bone();
scene.add(base, end);
scene.updateMatrixWorld(true);
const skeleton = new T.Skeleton([base, end]);
function specimen(dqs, x) {
  const g = new T.CylinderGeometry(0.59, 0.59, 2.15, 64, 32, false);
  const a = g.attributes.position,
    weights = [],
    indices = [],
    colors = [];
  for (let i = 0; i < a.count; i++) {
    const y = a.getY(i),
      t = T.MathUtils.clamp(y / 2.15 + 0.5, 0, 1),
      phi = Math.atan2(a.getZ(i), a.getX(i));
    indices.push(0, 1, 0, 0);
    weights.push(1 - t, t, 0, 0);
    let c = new T.Color(dqs ? '#6bbcaf' : '#cb8964');
    if (Math.cos(phi * 8) > 0.75) c.lerp(new T.Color('#e8deb5'), 0.72);
    const ring = Math.round(t * 32);
    if (ring % 4 === 0) c.multiplyScalar(0.79);
    colors.push(c.r, c.g, c.b);
  }
  g.setAttribute('skinWeight', new T.Float32BufferAttribute(weights, 4));
  g.setAttribute('skinIndex', new T.Uint16BufferAttribute(indices, 4));
  g.setAttribute('color', new T.Float32BufferAttribute(colors, 3));
  const material = new T.MeshStandardMaterial({ vertexColors: true, roughness: 0.49, metalness: 0.12 });
  const mesh = new T.SkinnedMesh(g, dqs ? enableDualQuaternionSkinning(material) : material);
  mesh.bindMode = 'detached';
  mesh.bind(skeleton, new T.Matrix4());
  mesh.position.x = x;
  mesh.frustumCulled = false;
  twist.add(mesh);
}
specimen(false, -1.03);
specimen(true, 1.03);
const body = new T.Mesh(
  new T.SphereGeometry(1, 40, 24),
  new T.MeshStandardMaterial({ color: '#7db5a4', roughness: 0.32, metalness: 0.22 }),
);
body.scale.set(0.55, 0.36, 1.12);
animal.add(body);
function bead(color, r, scale) {
  const m = new T.Mesh(new T.IcosahedronGeometry(r, 1), new T.MeshStandardMaterial({ color }));
  if (scale) m.scale.set(...scale);
  animal.add(m);
  return m;
}
for (const side of [-1, 1]) bead('#dfb479', 0.105).position.set(side * 0.26, 0.09, 0.94);
const rods = [],
  joints = [];
function rod(color, r) {
  const m = new T.Mesh(
    new T.CylinderGeometry(r * 0.66, r, 1, 12),
    new T.MeshStandardMaterial({ color, metalness: 0.15, roughness: 0.5 }),
  );
  animal.add(m);
  return m;
}
for (let i = 0; i < 6; i++) {
  rods.push(rod('#bf956a', 0.074), rod('#7da697', 0.058));
  joints.push(bead('#ddbd80', 0.083));
}
const tail = Array.from({ length: 14 }, (_, i) => rod('#b89e72', 0.095 * (1 - i / 17)));
const screw = new T.Group();
scene.add(screw);
screw.visible = false;
const up = new T.Vector3(0, 1, 0),
  axisPivot = new T.Vector3(0.65, 0, 0),
  rotation = new T.Quaternion().setFromAxisAngle(up, Math.PI * 0.9);
const translation = axisPivot
  .clone()
  .sub(axisPivot.clone().applyQuaternion(rotation))
  .add(new T.Vector3(0, 1.5, 0));
const startPose = DualQuaternion.fromRotationTranslation(new T.Quaternion(), new T.Vector3(-0.32, -0.75, 0));
const endPose = startPose.multiply(DualQuaternion.fromRotationTranslation(rotation, translation)),
  probe = new T.Vector3(-0.38, 0, 0);
const path = Array.from({ length: 97 }, (_, i) =>
  DualQuaternion.sclerp(startPose, endPose, i / 96).transformPoint(probe),
);
screw.add(
  new T.Line(new T.BufferGeometry().setFromPoints(path), new T.LineBasicMaterial({ color: '#eac08c' })),
);
for (let i = 0; i < path.length; i += 12) {
  const marker = new T.Mesh(
    new T.SphereGeometry(0.035, 12, 8),
    new T.MeshBasicMaterial({ color: '#82b8ad' }),
  );
  marker.position.copy(path[i]);
  screw.add(marker);
}
const carriage = new T.Group();
screw.add(carriage);
carriage.add(new T.AxesHelper(0.5));
const marker = new T.Mesh(
  new T.IcosahedronGeometry(0.19, 1),
  new T.MeshStandardMaterial({ color: '#d2a476' }),
);
marker.position.copy(probe);
carriage.add(marker);
let fraction = 0.5;
function screwPose() {
  const pose = DualQuaternion.sclerp(startPose, endPose, fraction);
  pose.getTranslation(carriage.position);
  pose.getRotation(carriage.quaternion);
  state.values = {
    mode,
    fraction,
    angle: (2 * Math.acos(pose.real.w) * 180) / Math.PI,
    height: carriage.position.y,
  };
  metrics({
    'ScLERP 进度': fraction.toFixed(2),
    累计转角: state.values.angle.toFixed(1) + '°',
    刚体高度: carriage.position.y.toFixed(4),
    采样姿态: 97,
  });
}
function link(mesh, a, b) {
  const delta = b.clone().sub(a);
  mesh.position.addVectors(a, b).multiplyScalar(0.5);
  mesh.scale.y = delta.length();
  mesh.quaternion.setFromUnitVectors(up, delta.normalize());
}
const spring = new SecondOrderScalar(2, 0.72, 0.2),
  identity = DualQuaternion.identity(),
  tip = new DualQuaternion();
function measure() {
  const radians = T.MathUtils.degToRad(angle);
  end.rotation.y = radians;
  end.updateMatrixWorld();
  skeleton.update();
  const rotated = new T.Vector3(0.59, 0, 0).applyQuaternion(end.quaternion),
    linear = rotated.add(new T.Vector3(0.59, 0, 0)).multiplyScalar(0.5);
  const out = new Float32Array(3);
  DualQuaternion.fromRotationTranslation(end.quaternion, new T.Vector3(), tip);
  skinVerticesDualQuaternion(
    new Float32Array([0.59, 0, 0]),
    null,
    new Uint16Array([0, 1, 0, 0]),
    new Float32Array([0.5, 0.5, 0, 0]),
    [identity, tip],
    out,
  );
  state.values = { mode, angle, lbs: linear.length(), dqs: Math.hypot(...out) };
  metrics({
    骨骼扭转: angle + '°',
    'LBS 中截半径': linear.length().toFixed(4),
    'DQS 中截半径': state.values.dqs.toFixed(4),
    静止半径: '0.5900',
  });
}
function updateMode(value) {
  mode = value;
  animal.visible = mode === 'gait';
  twist.visible = mode === 'twist';
  screw.visible = mode === 'screw';
  if (screw.visible) {
    caption('金线是刚体上同一材料点的螺旋轨迹');
    screwPose();
    return;
  }
  caption(
    animal.visible
      ? '六足步态 · 橙色关节为解析 IK 膝点'
      : '左侧 LBS　/　右侧 DQS　·　纵向条纹标记同一组材料点',
  );
  if (!animal.visible) measure();
}
select(
  'mode',
  '观察对象',
  [
    ['twist', '扭转试件'],
    ['gait', '六足步态'],
    ['screw', 'ScLERP 螺旋运动'],
  ],
  mode,
  updateMode,
);
range('twist', '骨骼扭角 / °', 0, 180, 1, angle, (n) => {
  angle = n;
  if (mode === 'twist') measure();
});
range('fraction', '螺旋插值进度', 0, 1, 0.01, fraction, (n) => {
  fraction = n;
  if (mode === 'screw') screwPose();
});
range('speed', '步态频率 / Hz', 0.2, 2, 0.05, speed, (n) => (speed = n));
let lastPanel = 0;
state.frame = (dt, t) => {
  if (mode !== 'gait') return;
  phase += dt * speed * 2 * Math.PI;
  const lift = spring.update(dt, Math.sin(phase * 2) * 0.075);
  body.position.y = lift;
  let error = 0;
  for (let i = 0; i < 6; i++) {
    const side = i % 2 ? 1 : -1,
      z = (Math.floor(i / 2) - 1) * 0.67,
      foot = sampleGaitCycle(phase / (2 * Math.PI), 0.57, 0.3, 0.55, 0.5 * ((i % 2) + Math.floor(i / 2)));
    const root = new T.Vector3(side * 0.36, lift, z),
      goal = new T.Vector3(side * 1.05, -1 + foot.lift, z + foot.forward);
    const ik = solveTwoBoneIK(root, goal, new T.Vector3(side * 1.7, 0.6, z), 0.77, 0.78);
    link(rods[2 * i], root, ik.mid);
    link(rods[2 * i + 1], ik.mid, ik.end);
    joints[i].position.copy(ik.mid);
    error = Math.max(error, ik.end.distanceTo(goal));
  }
  const chain = Array.from({ length: 5 }, (_, i) => new T.Vector3(0, lift + 0.07 * i, -0.77 - i * 0.31));
  const result = solveFABRIK(chain, new T.Vector3(0.55 * Math.sin(phase * 0.6), lift + 0.48, -1.78), {
    maxConeAngles: [Math.PI, 1, 1, 1],
    maxIterations: 18,
  });
  const frames = new CentripetalSpline(result.positions).computeBishopFrames(15);
  for (let i = 0; i < 14; i++) link(tail[i], frames[i].position, frames[i + 1].position);
  if (t - lastPanel > 0.12 || state.values.mode !== 'gait') {
    lastPanel = t;
    state.values = { mode, legs: 6, ikError: error, tailError: result.error, frames: frames.length };
    metrics({
      足部接触链: '6',
      最大足端误差: error.toExponential(2),
      '尾部 FABRIK 残差': result.error.toFixed(4),
      'Bishop 标架': frames.length,
    });
  }
};
updateMode(mode);
ready();
