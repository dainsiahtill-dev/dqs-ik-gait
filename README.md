# @monster-world/dqs-ik-gait

Rigid-bone dual-quaternion skinning for Three.js, screw interpolation, analytical two-bone IK, cone-constrained FABRIK, second-order springs, gait cycles and Bishop frames.

![Twist & gait interactive laboratory](examples/preview.png)

## 实验室

[打开在线实验室 / Open the interactive lab](https://dainsiahtill-dev.github.io/dqs-ik-gait/)

将扭角拖到 180°，观察同一根圆柱的中截面。切换到六足步态可看足端误差、尾部限位和标架，也可以沿螺旋轨迹检查 ScLERP 刚体姿态。

已构建的单文件实验室可下载后直接用浏览器打开。页面包含运行代码、Three.js 和程序生成的试件，支持离线操作。[独立实验室文件](docs/index.html)

浏览器实测数据随示例提供。[验收结果](examples/verification.json)

## Run and verify

Use Node.js 22.12 or later. In a standalone checkout run the following commands.

```sh
npm install
npm test
npm run lab
```

The local server listens at [127.0.0.1:4311](http://127.0.0.1:4311/). Set `PORT` to override it. Run `npm run test:browser` for desktop/mobile captures and numeric assertions. It starts a temporary server, uses installed Chrome or Playwright Chromium, and writes screenshots and `browser.json` to `artifacts/`. Use `npx playwright-core install chromium` to install the latter, or set `CHROME_PATH` to a browser executable.

`npm run lab:standalone` regenerates the single-file HTML. `npm pack` builds an installable ESM tarball with declarations, original source, the interactive example and its tests.

## API

```js
import { MeshStandardMaterial, Quaternion, Vector3 } from 'three';
import { enableDualQuaternionSkinning, DualQuaternion, solveTwoBoneIK, sampleGaitCycle } from '@monster-world/dqs-ik-gait';

const material = enableDualQuaternionSkinning(new MeshStandardMaterial());
const a = DualQuaternion.identity();
const b = DualQuaternion.fromRotationTranslation(
  new Quaternion().setFromAxisAngle(new Vector3(0, 1, 0), Math.PI),
  new Vector3(0, 2, 0),
);
const pose = DualQuaternion.sclerp(a, b, 0.5);
const foot = sampleGaitCycle(0.72, 0.56, 0.25);
const leg = solveTwoBoneIK(new Vector3(), new Vector3(0.7, -1 + foot.lift, foot.forward),
  new Vector3(1, 0.5, 0), 0.8, 0.8);
```

Use the material with a Three.js `SkinnedMesh` and a rigid rotation/translation bone palette. The adapter reads Three's bone texture and bind matrices. Apply it to custom depth/distance materials for shadow passes. Nonuniform bone scale requires a separate scale model.

The CPU buffer path accepts four influences per vertex. The IK functions return explicit end-point errors or reachability. `maxConeAngles[i]` limits the bend between incoming and outgoing segments at interior joint `i`. `SecondOrderScalar` and `SecondOrderVector3` advance spring state with a step in seconds. `CentripetalSpline.computeBishopFrames` samples a rotation-minimizing frame along arc length.

## License

The package and its procedural examples use the MIT license. The standalone page includes the Three.js MIT notice. [License](LICENSE)
