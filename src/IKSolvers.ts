import { Quaternion, Vector3 } from 'three';

export interface TwoBoneIKResult {
  root: Vector3;
  mid: Vector3;
  end: Vector3;
  upperAngle: number;
  lowerAngle: number;
  reachable: boolean;
}

/**
 * Closed-form Analytical 2-Bone IK Solver ($O(1)$, zero iterations).
 * Solves hip-knee-ankle / shoulder-elbow-wrist chains using the law of cosines
 * with explicit pole-vector knee/elbow plane orientation and soft-stretch clamping.
 */
export function solveTwoBoneIK(
  root: Vector3,
  target: Vector3,
  poleTarget: Vector3,
  upperLen: number,
  lowerLen: number,
  maxStretchRatio = 0.9995,
): TwoBoneIKResult {
  const toTarget = target.clone().sub(root);
  const rawDist = toTarget.length();
  const minDist = Math.abs(upperLen - lowerLen) + 1e-5;
  const maxDist = (upperLen + lowerLen) * maxStretchRatio;
  const reachable = rawDist >= minDist && rawDist <= maxDist;
  const dist = Math.max(minDist, Math.min(maxDist, rawDist));

  const dir = rawDist > 1e-8 ? toTarget.divideScalar(rawDist) : new Vector3(0, 0, -1);

  // Build bend plane orthogonal basis from dir & poleTarget
  const toPole = poleTarget.clone().sub(root);
  const poleProj = toPole.addScaledVector(dir, -toPole.dot(dir));
  const bendDir =
    poleProj.lengthSq() > 1e-10
      ? poleProj.normalize()
      : Math.abs(dir.z) < 0.9
        ? new Vector3(0, 0, 1).cross(dir).normalize()
        : new Vector3(1, 0, 0).cross(dir).normalize();

  // Law of cosines: cos(alpha) = (L1^2 + d^2 - L2^2) / (2 * L1 * d)
  const cosAlpha = Math.max(
    -1,
    Math.min(1, (upperLen * upperLen + dist * dist - lowerLen * lowerLen) / (2 * upperLen * dist)),
  );
  const sinAlpha = Math.sqrt(Math.max(0, 1 - cosAlpha * cosAlpha));
  const cosBeta = Math.max(
    -1,
    Math.min(1, (upperLen * upperLen + lowerLen * lowerLen - dist * dist) / (2 * upperLen * lowerLen)),
  );

  const mid = root
    .clone()
    .addScaledVector(dir, upperLen * cosAlpha)
    .addScaledVector(bendDir, upperLen * sinAlpha);
  const end = root.clone().addScaledVector(dir, dist);

  return {
    root: root.clone(),
    mid,
    end,
    upperAngle: Math.acos(cosAlpha),
    lowerAngle: Math.PI - Math.acos(cosBeta),
    reachable,
  };
}

export interface FABRIKOptions {
  maxIterations?: number;
  tolerance?: number;
  /** Optional per-joint maximum conical bend angle in radians (length = joints.length - 1). */
  maxConeAngles?: readonly number[];
  /** Optional world-space pole vector pulling intermediate joints toward natural bend direction. */
  poleTarget?: Vector3;
  poleWeight?: number;
}

export interface FABRIKResult {
  positions: Vector3[];
  iterations: number;
  error: number;
  converged: boolean;
}

/**
 * FABRIK (Forward And Backward Reaching Inverse Kinematics, Aristidou & Lasenby 2011)
 * with optional conical joint-angle limits and pole-vector guidance for arbitrary N-bone chains
 * (legs, arms, spines, necks, tails, tentacles).
 */
export function solveFABRIK(
  joints: readonly Vector3[],
  target: Vector3,
  options: FABRIKOptions = {},
): FABRIKResult {
  const n = joints.length;
  if (n < 2) {
    return { positions: joints.map((p) => p.clone()), iterations: 0, error: 0, converged: true };
  }

  const maxIterations = options.maxIterations ?? 16;
  const tolerance = options.tolerance ?? 1e-4;
  const maxConeAngles = options.maxConeAngles;
  const poleTarget = options.poleTarget;
  const poleWeight = options.poleWeight ?? 0.15;

  const pos = joints.map((p) => p.clone());
  const lengths = new Float64Array(n - 1);
  let totalLength = 0;
  for (let i = 0; i < n - 1; i++) {
    const len = pos[i]!.distanceTo(pos[i + 1]!);
    lengths[i] = len;
    totalLength += len;
  }

  const origin = pos[0]!.clone();
  const rootToTarget = origin.distanceTo(target);

  // Unreachable fast-path: align along straight line toward target
  if (rootToTarget >= totalLength - 1e-6) {
    const dir = target.clone().sub(origin).normalize();
    for (let i = 0; i < n - 1; i++) {
      pos[i + 1]!.copy(pos[i]!).addScaledVector(dir, lengths[i]!);
    }
    const err = pos[n - 1]!.distanceTo(target);
    return { positions: pos, iterations: 1, error: err, converged: err <= tolerance };
  }

  const dir = new Vector3();
  const prevDir = new Vector3();
  const clamped = new Vector3();
  let iter = 0;
  let error = pos[n - 1]!.distanceTo(target);

  while (iter < maxIterations && (error > tolerance || (iter === 0 && maxConeAngles !== undefined))) {
    iter++;

    // Optional pole-vector gentle attraction on interior joints before reach passes
    if (poleTarget && poleWeight > 0) {
      for (let i = 1; i < n - 1; i++) {
        pos[i]!.lerp(poleTarget, poleWeight * 0.25);
      }
    }

    // Stage 1: Forward reaching (end-effector -> root)
    pos[n - 1]!.copy(target);
    for (let i = n - 2; i >= 0; i--) {
      dir.subVectors(pos[i]!, pos[i + 1]!);
      const d = dir.length();
      if (d > 1e-9) dir.multiplyScalar(1 / d);
      else dir.set(0, 0, 1);
      pos[i]!.copy(pos[i + 1]!).addScaledVector(dir, lengths[i]!);
    }

    // Stage 2: Backward reaching (root -> end-effector) + conical angle limits
    pos[0]!.copy(origin);
    for (let i = 0; i < n - 1; i++) {
      dir.subVectors(pos[i + 1]!, pos[i]!);
      const d = dir.length();
      if (d > 1e-9) dir.multiplyScalar(1 / d);
      else dir.set(0, 0, -1);

      if (i > 0 && maxConeAngles && maxConeAngles[i] !== undefined) {
        const limit = maxConeAngles[i]!;
        prevDir.subVectors(pos[i]!, pos[i - 1]!).normalize();
        const dot = Math.max(-1, Math.min(1, prevDir.dot(dir)));
        const angle = Math.acos(dot);
        if (angle > limit && angle > 1e-6) {
          // Project dir onto cone boundary around prevDir
          clamped.copy(dir).addScaledVector(prevDir, -dot);
          if (clamped.lengthSq() <= 1e-12) {
            clamped.set(Math.abs(prevDir.x)<0.8 ? 1 : 0,Math.abs(prevDir.x)<0.8 ? 0 : 1,0).cross(prevDir);
          }
          clamped.normalize();
          dir.copy(prevDir).multiplyScalar(Math.cos(limit)).addScaledVector(clamped,Math.sin(limit));
        }
      }

      pos[i + 1]!.copy(pos[i]!).addScaledVector(dir, lengths[i]!);
    }

    error = pos[n - 1]!.distanceTo(target);
  }

  return { positions: pos, iterations: iter, error, converged: error <= tolerance };
}

/**
 * Conically clamped Look-At Aim IK solver for creature heads and eyes.
 * Computes a local rotation delta aligning `forwardAxis` toward `localTargetDir`
 * clamped within `maxYaw` and `maxPitch` (radians).
 */
export function solveLookAtIK(
  localTargetDir: Vector3,
  forwardAxis = new Vector3(0, -1, 0),
  upAxis = new Vector3(0, 0, 1),
  maxYaw = Math.PI * 0.35,
  maxPitch = Math.PI * 0.25,
  weight = 1,
): Quaternion {
  if (localTargetDir.lengthSq() < 1e-10 || weight <= 0) return new Quaternion();

  const rightAxis = new Vector3().crossVectors(forwardAxis, upAxis).normalize();
  const dir = localTargetDir.clone().normalize();

  const f = dir.dot(forwardAxis);
  const r = dir.dot(rightAxis);
  const u = dir.dot(upAxis);

  const yaw = Math.max(-maxYaw, Math.min(maxYaw, Math.atan2(r, Math.max(1e-4, f))));
  const horiz = Math.hypot(r, Math.max(1e-4, f));
  const pitch = Math.max(-maxPitch, Math.min(maxPitch, Math.atan2(u, horiz)));

  const qYaw = new Quaternion().setFromAxisAngle(upAxis, -yaw * weight);
  const qPitch = new Quaternion().setFromAxisAngle(rightAxis, pitch * weight);
  return qYaw.multiply(qPitch);
}
