import { Quaternion, Vector3 } from 'three';

export interface CurveFrame {
  position: Vector3;
  tangent: Vector3;
  normal: Vector3;
  binormal: Vector3;
  u: number;
}

/**
 * Evaluates a single Centripetal Catmull-Rom spline segment (α = 0.5) using
 * the Barry-Goldman pyramidal formulation. Guaranteed free of cusps and
 * self-intersections even with unevenly spaced control points.
 */
export function evalCentripetalCatmullRom(
  p0: Vector3,
  p1: Vector3,
  p2: Vector3,
  p3: Vector3,
  u: number,
  out = new Vector3(),
): Vector3 {
  const t0 = 0;
  const t1 = t0 + Math.pow(Math.max(1e-8, p0.distanceToSquared(p1)), 0.25);
  const t2 = t1 + Math.pow(Math.max(1e-8, p1.distanceToSquared(p2)), 0.25);
  const t3 = t2 + Math.pow(Math.max(1e-8, p2.distanceToSquared(p3)), 0.25);

  const t = t1 + u * (t2 - t1);

  const lerp2 = (a: Vector3, b: Vector3, ta: number, tb: number, dst: Vector3) => {
    const denom = tb - ta;
    const w = Math.abs(denom) > 1e-10 ? (t - ta) / denom : 0;
    dst.set(a.x + (b.x - a.x) * w, a.y + (b.y - a.y) * w, a.z + (b.z - a.z) * w);
  };

  const a1 = new Vector3(), a2 = new Vector3(), a3 = new Vector3();
  const b1 = new Vector3(), b2 = new Vector3();
  lerp2(p0, p1, t0, t1, a1);
  lerp2(p1, p2, t1, t2, a2);
  lerp2(p2, p3, t2, t3, a3);
  lerp2(a1, a2, t0, t2, b1);
  lerp2(a2, a3, t1, t3, b2);
  lerp2(b1, b2, t1, t2, out);
  return out;
}

/**
 * Arc-length parameterized Centripetal Catmull-Rom 3D curve with
 * Parallel Transport (Bishop) Rotation-Minimizing Frames (RMF).
 *
 * Unlike Frenet-Serret frames, Bishop frames never abruptly flip at curvature
 * inflection points — essential for procedural spines, tails, necks, and camera rails.
 */
export class CentripetalSpline {
  readonly points: readonly Vector3[];
  private readonly arcLengths: Float64Array;
  private readonly samplePositions: Vector3[];
  readonly totalLength: number;

  constructor(controlPoints: readonly Vector3[], lutResolution = 128) {
    if (controlPoints.length < 2) {
      throw new Error('CentripetalSpline requires at least 2 control points');
    }
    this.points = controlPoints.map((p) => p.clone());
    const samples = Math.max(8, lutResolution);
    this.arcLengths = new Float64Array(samples + 1);
    this.samplePositions = new Array(samples + 1);

    let accum = 0;
    for (let i = 0; i <= samples; i++) {
      const u = i / samples;
      const p = this.evaluate(u);
      this.samplePositions[i] = p;
      if (i > 0) accum += p.distanceTo(this.samplePositions[i - 1]!);
      this.arcLengths[i] = accum;
    }
    this.totalLength = accum;
  }

  evaluate(u: number, out = new Vector3()): Vector3 {
    const pts = this.points;
    const n = pts.length;
    const clamped = Math.max(0, Math.min(1, u));
    const segCount = n - 1;
    const scaled = clamped * segCount;
    const seg = Math.min(segCount - 1, Math.floor(scaled));
    const localU = scaled - seg;

    const p1 = pts[seg]!;
    const p2 = pts[seg + 1]!;
    // Ghost endpoints via reflection for smooth C1 boundary derivatives
    const p0 = seg > 0 ? pts[seg - 1]! : p1.clone().multiplyScalar(2).sub(p2);
    const p3 = seg + 2 < n ? pts[seg + 2]! : p2.clone().multiplyScalar(2).sub(p1);

    return evalCentripetalCatmullRom(p0, p1, p2, p3, localU, out);
  }

  /**
   * Maps normalized arc-length `s ∈ [0, 1]` to parameter `u ∈ [0, 1]` via binary search.
   */
  arcLengthToU(s: number): number {
    const clamped = Math.max(0, Math.min(1, s));
    if (this.totalLength < 1e-9) return clamped;
    const target = clamped * this.totalLength;
    const lut = this.arcLengths;
    let lo = 0;
    let hi = lut.length - 1;
    while (lo < hi - 1) {
      const mid = (lo + hi) >> 1;
      if (lut[mid]! < target) lo = mid;
      else hi = mid;
    }
    const segLen = lut[hi]! - lut[lo]!;
    const frac = segLen > 1e-10 ? (target - lut[lo]!) / segLen : 0;
    return (lo + frac) / (lut.length - 1);
  }

  sampleByArcLength(s: number, out = new Vector3()): Vector3 {
    return this.evaluate(this.arcLengthToU(s), out);
  }

  /**
   * Computes `count` evenly arc-length spaced twist-free Parallel Transport (Bishop) frames.
   */
  computeBishopFrames(count: number, initialUp = new Vector3(0, 0, 1)): CurveFrame[] {
    const n = Math.max(2, count);
    const frames: CurveFrame[] = [];
    const positions: Vector3[] = [];
    const tangents: Vector3[] = [];

    for (let i = 0; i < n; i++) {
      const s = i / (n - 1);
      positions.push(this.sampleByArcLength(s));
    }

    for (let i = 0; i < n; i++) {
      const t = new Vector3();
      if (i === 0) t.subVectors(positions[1]!, positions[0]!);
      else if (i === n - 1) t.subVectors(positions[n - 1]!, positions[n - 2]!);
      else t.subVectors(positions[i + 1]!, positions[i - 1]!);
      if (t.lengthSq() < 1e-12) t.set(0, 1, 0);
      else t.normalize();
      tangents.push(t);
    }

    // Initial orthonormal frame
    const t0 = tangents[0]!;
    let normal = initialUp.clone().addScaledVector(t0, -initialUp.dot(t0));
    if (normal.lengthSq() < 1e-8) {
      const alt = Math.abs(t0.x) < 0.9 ? new Vector3(1, 0, 0) : new Vector3(0, 1, 0);
      normal = alt.addScaledVector(t0, -alt.dot(t0));
    }
    normal.normalize();
    let binormal = new Vector3().crossVectors(t0, normal).normalize();
    frames.push({ position: positions[0]!, tangent: t0, normal: normal.clone(), binormal: binormal.clone(), u: 0 });

    const q = new Quaternion();
    for (let i = 1; i < n; i++) {
      const prevT = tangents[i - 1]!;
      const currT = tangents[i]!;
      // Parallel transport: minimal rotation mapping prevT -> currT
      q.setFromUnitVectors(prevT, currT);
      normal = normal.clone().applyQuaternion(q);
      // Re-orthogonalize against floating-point drift
      normal.addScaledVector(currT, -normal.dot(currT)).normalize();
      binormal = new Vector3().crossVectors(currT, normal).normalize();
      frames.push({
        position: positions[i]!,
        tangent: currT,
        normal: normal.clone(),
        binormal: binormal.clone(),
        u: i / (n - 1),
      });
    }

    return frames;
  }
}
