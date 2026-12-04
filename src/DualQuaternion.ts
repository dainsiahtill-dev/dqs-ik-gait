import { Matrix4, Quaternion, Vector3, type BufferGeometry } from 'three';

/**
 * Unit Dual Quaternion q = q_r + ε * q_d representing a 3D rigid body transformation (SE(3)).
 *
 * Dual-Quaternion Skinning (Kavan et al., I3D 2007 / TOG 2008) eliminates the classic
 * Linear Blend Skinning (LBS) "candy-wrapper" volume collapse artifact under joint twist.
 */
export class DualQuaternion {
  readonly real: Quaternion;
  readonly dual: Quaternion;

  constructor(real = new Quaternion(0, 0, 0, 1), dual = new Quaternion(0, 0, 0, 0)) {
    this.real = real;
    this.dual = dual;
  }

  static identity(): DualQuaternion {
    return new DualQuaternion(new Quaternion(0, 0, 0, 1), new Quaternion(0, 0, 0, 0));
  }

  static fromRotationTranslation(q: Quaternion, t: Vector3, out = new DualQuaternion()): DualQuaternion {
    out.real.copy(q).normalize();
    const rx = out.real.x;
    const ry = out.real.y;
    const rz = out.real.z;
    const rw = out.real.w;
    // q_d = 0.5 * (t_x i + t_y j + t_z k) * q_r
    out.dual.set(
      0.5 * (t.x * rw + t.y * rz - t.z * ry),
      0.5 * (-t.x * rz + t.y * rw + t.z * rx),
      0.5 * (t.x * ry - t.y * rx + t.z * rw),
      0.5 * (-t.x * rx - t.y * ry - t.z * rz),
    );
    return out;
  }

  static fromMatrix4(m: Matrix4, out = new DualQuaternion()): DualQuaternion {
    const pos = new Vector3();
    const rot = new Quaternion();
    const scl = new Vector3();
    m.decompose(pos, rot, scl);
    return DualQuaternion.fromRotationTranslation(rot, pos, out);
  }

  clone(): DualQuaternion {
    return new DualQuaternion(this.real.clone(), this.dual.clone());
  }

  copy(other: DualQuaternion): this {
    this.real.copy(other.real);
    this.dual.copy(other.dual);
    return this;
  }

  setZero(): this {
    this.real.set(0, 0, 0, 0);
    this.dual.set(0, 0, 0, 0);
    return this;
  }

  /**
   * Normalizes the dual quaternion to unit length and enforces orthogonality (real · dual = 0).
   */
  normalize(): this {
    const r = this.real;
    const d = this.dual;
    const magSq = r.x * r.x + r.y * r.y + r.z * r.z + r.w * r.w;
    if (magSq < 1e-16) {
      r.set(0, 0, 0, 1);
      d.set(0, 0, 0, 0);
      return this;
    }
    const invMag = 1 / Math.sqrt(magSq);
    r.x *= invMag;
    r.y *= invMag;
    r.z *= invMag;
    r.w *= invMag;
    d.x *= invMag;
    d.y *= invMag;
    d.z *= invMag;
    d.w *= invMag;
    // Gram-Schmidt orthogonalization: d = d - (r · d) * r
    const dot = r.x * d.x + r.y * d.y + r.z * d.z + r.w * d.w;
    d.x -= dot * r.x;
    d.y -= dot * r.y;
    d.z -= dot * r.z;
    d.w -= dot * r.w;
    return this;
  }

  multiply(rhs: DualQuaternion, out = new DualQuaternion()): DualQuaternion {
    const a = this.real;
    const b = this.dual;
    const c = rhs.real;
    const d = rhs.dual;

    const r = new Quaternion().multiplyQuaternions(a, c);
    const ad = new Quaternion().multiplyQuaternions(a, d);
    const bc = new Quaternion().multiplyQuaternions(b, c);
    out.real.copy(r);
    out.dual.set(ad.x + bc.x, ad.y + bc.y, ad.z + bc.z, ad.w + bc.w);
    return out;
  }

  getTranslation(out = new Vector3()): Vector3 {
    const r = this.real;
    const d = this.dual;
    // t = 2 * q_d * conj(q_r)
    out.set(
      2 * (-d.w * r.x + d.x * r.w - d.y * r.z + d.z * r.y),
      2 * (-d.w * r.y + d.x * r.z + d.y * r.w - d.z * r.x),
      2 * (-d.w * r.z - d.x * r.y + d.y * r.x + d.z * r.w),
    );
    return out;
  }

  getRotation(out = new Quaternion()): Quaternion {
    return out.copy(this.real);
  }

  /**
   * Transforms a 3D point directly using the unit dual quaternion (zero matrix allocation).
   */
  transformPoint(v: Vector3, out = new Vector3()): Vector3 {
    const rx = this.real.x;
    const ry = this.real.y;
    const rz = this.real.z;
    const rw = this.real.w;
    const dx = this.dual.x;
    const dy = this.dual.y;
    const dz = this.dual.z;
    const dw = this.dual.w;

    // Rotate v by q_r: v' = v + 2 * cross(q_r.xyz, cross(q_r.xyz, v) + q_r.w * v)
    const cx = ry * v.z - rz * v.y + rw * v.x;
    const cy = rz * v.x - rx * v.z + rw * v.y;
    const cz = rx * v.y - ry * v.x + rw * v.z;

    const tx = 2 * (-dw * rx + dx * rw - dy * rz + dz * ry);
    const ty = 2 * (-dw * ry + dx * rz + dy * rw - dz * rx);
    const tz = 2 * (-dw * rz - dx * ry + dy * rx + dz * rw);

    out.set(
      v.x + 2 * (ry * cz - rz * cy) + tx,
      v.y + 2 * (rz * cx - rx * cz) + ty,
      v.z + 2 * (rx * cy - ry * cx) + tz,
    );
    return out;
  }

  /**
   * Transforms a 3D normal/direction vector (rotation only).
   */
  transformVector(v: Vector3, out = new Vector3()): Vector3 {
    const rx = this.real.x;
    const ry = this.real.y;
    const rz = this.real.z;
    const rw = this.real.w;
    const cx = ry * v.z - rz * v.y + rw * v.x;
    const cy = rz * v.x - rx * v.z + rw * v.y;
    const cz = rx * v.y - ry * v.x + rw * v.z;
    out.set(
      v.x + 2 * (ry * cz - rz * cy),
      v.y + 2 * (rz * cx - rx * cz),
      v.z + 2 * (rx * cy - ry * cx),
    );
    return out;
  }

  /**
   * Screw Linear Interpolation (ScLERP) between two unit dual quaternions along
   * the shortest constant-velocity helical path in SE(3).
   */
  static sclerp(a: DualQuaternion, b: DualQuaternion, t: number, out = new DualQuaternion()): DualQuaternion {
    // Shortest-path antipodal hemisphere check
    const dot = a.real.dot(b.real);
    const sign = dot < 0 ? -1 : 1;

    // Relative transform: diff = conj(a) * (sign * b)
    const ar = a.real;
    const ad = a.dual;
    const br = new Quaternion(b.real.x * sign, b.real.y * sign, b.real.z * sign, b.real.w * sign);
    const bd = new Quaternion(b.dual.x * sign, b.dual.y * sign, b.dual.z * sign, b.dual.w * sign);

    const aConj = new DualQuaternion(
      new Quaternion(-ar.x, -ar.y, -ar.z, ar.w),
      new Quaternion(-ad.x, -ad.y, -ad.z, ad.w),
    );
    const diff = aConj.multiply(new DualQuaternion(br, bd));
    diff.normalize();

    const sinHalf = Math.hypot(diff.real.x, diff.real.y, diff.real.z);
    const cosHalf = Math.max(-1, Math.min(1, diff.real.w));

    let powReal: Quaternion;
    let powDual: Quaternion;

    if (sinHalf === 0) {
      // Pure translation screw
      const trans = diff.getTranslation();
      trans.multiplyScalar(t);
      const pow = DualQuaternion.fromRotationTranslation(new Quaternion(0, 0, 0, 1), trans);
      return a.multiply(pow, out).normalize();
    }

    const invSin = 1 / sinHalf;
    const halfAngle = Math.atan2(sinHalf, cosHalf);
    const pitch = -2 * diff.dual.w * invSin;

    const axisX = diff.real.x * invSin;
    const axisY = diff.real.y * invSin;
    const axisZ = diff.real.z * invSin;

    const mX = (diff.dual.x - axisX * pitch * 0.5 * cosHalf) * invSin;
    const mY = (diff.dual.y - axisY * pitch * 0.5 * cosHalf) * invSin;
    const mZ = (diff.dual.z - axisZ * pitch * 0.5 * cosHalf) * invSin;

    const tHalfAngle = t * halfAngle;
    const tPitchHalf = t * pitch * 0.5;
    const sinT = Math.sin(tHalfAngle);
    const cosT = Math.cos(tHalfAngle);

    powReal = new Quaternion(axisX * sinT, axisY * sinT, axisZ * sinT, cosT);
    powDual = new Quaternion(
      sinT * mX + tPitchHalf * cosT * axisX,
      sinT * mY + tPitchHalf * cosT * axisY,
      sinT * mZ + tPitchHalf * cosT * axisZ,
      -tPitchHalf * sinT,
    );

    return a.multiply(new DualQuaternion(powReal, powDual), out).normalize();
  }
}

/**
 * High-speed Dual-Quaternion Skinning (DLB) directly over flat TypedArray vertex buffers.
 * Automatically aligns bone hemispheres against the primary influence to prevent collapse.
 */
export function skinVerticesDualQuaternion(
  restPositions: Float32Array,
  restNormals: Float32Array | null,
  skinIndices: Uint16Array | Uint32Array,
  skinWeights: Float32Array,
  boneDQs: readonly DualQuaternion[],
  outPositions: Float32Array,
  outNormals?: Float32Array,
): void {
  const vertexCount = restPositions.length / 3;

  for (let i = 0; i < vertexCount; i++) {
    const i4 = i * 4;
    const b0 = skinIndices[i4]!;
    const b1 = skinIndices[i4 + 1]!;
    const b2 = skinIndices[i4 + 2]!;
    const b3 = skinIndices[i4 + 3]!;

    const w0 = skinWeights[i4]!;
    const w1 = skinWeights[i4 + 1]!;
    const w2 = skinWeights[i4 + 2]!;
    const w3 = skinWeights[i4 + 3]!;

    const dq0 = boneDQs[w0 > 0 ? b0 : w1 > 0 ? b1 : w2 > 0 ? b2 : b3];
    if (!(w0 > 0 || w1 > 0 || w2 > 0 || w3 > 0)) {
      for (let k=3*i;k<3*i+3;k++) {
        outPositions[k]=restPositions[k]!;
        if (restNormals && outNormals) outNormals[k]=restNormals[k]!;
      }
      continue;
    }
    if (!dq0) throw new RangeError('Skin index outside bone palette');
    let rx = dq0.real.x * w0;
    let ry = dq0.real.y * w0;
    let rz = dq0.real.z * w0;
    let rw = dq0.real.w * w0;
    let dx = dq0.dual.x * w0;
    let dy = dq0.dual.y * w0;
    let dz = dq0.dual.z * w0;
    let dw = dq0.dual.w * w0;

    const r0x = dq0.real.x;
    const r0y = dq0.real.y;
    const r0z = dq0.real.z;
    const r0w = dq0.real.w;

    if (w1 > 0) {
      const dq = boneDQs[b1]!;
      const s = dq.real.x * r0x + dq.real.y * r0y + dq.real.z * r0z + dq.real.w * r0w < 0 ? -w1 : w1;
      rx += dq.real.x * s; ry += dq.real.y * s; rz += dq.real.z * s; rw += dq.real.w * s;
      dx += dq.dual.x * s; dy += dq.dual.y * s; dz += dq.dual.z * s; dw += dq.dual.w * s;
    }
    if (w2 > 0) {
      const dq = boneDQs[b2]!;
      const s = dq.real.x * r0x + dq.real.y * r0y + dq.real.z * r0z + dq.real.w * r0w < 0 ? -w2 : w2;
      rx += dq.real.x * s; ry += dq.real.y * s; rz += dq.real.z * s; rw += dq.real.w * s;
      dx += dq.dual.x * s; dy += dq.dual.y * s; dz += dq.dual.z * s; dw += dq.dual.w * s;
    }
    if (w3 > 0) {
      const dq = boneDQs[b3]!;
      const s = dq.real.x * r0x + dq.real.y * r0y + dq.real.z * r0z + dq.real.w * r0w < 0 ? -w3 : w3;
      rx += dq.real.x * s; ry += dq.real.y * s; rz += dq.real.z * s; rw += dq.real.w * s;
      dx += dq.dual.x * s; dy += dq.dual.y * s; dz += dq.dual.z * s; dw += dq.dual.w * s;
    }

    const invLen = 1 / Math.sqrt(rx * rx + ry * ry + rz * rz + rw * rw || 1);
    rx *= invLen; ry *= invLen; rz *= invLen; rw *= invLen;
    dx *= invLen; dy *= invLen; dz *= invLen; dw *= invLen;

    const i3 = i * 3;
    const vx = restPositions[i3]!;
    const vy = restPositions[i3 + 1]!;
    const vz = restPositions[i3 + 2]!;

    const cx = ry * vz - rz * vy + rw * vx;
    const cy = rz * vx - rx * vz + rw * vy;
    const cz = rx * vy - ry * vx + rw * vz;

    const tx = 2 * (-dw * rx + dx * rw - dy * rz + dz * ry);
    const ty = 2 * (-dw * ry + dx * rz + dy * rw - dz * rx);
    const tz = 2 * (-dw * rz - dx * ry + dy * rx + dz * rw);

    outPositions[i3] = vx + 2 * (ry * cz - rz * cy) + tx;
    outPositions[i3 + 1] = vy + 2 * (rz * cx - rx * cz) + ty;
    outPositions[i3 + 2] = vz + 2 * (rx * cy - ry * cx) + tz;

    if (restNormals && outNormals) {
      const nx = restNormals[i3]!;
      const ny = restNormals[i3 + 1]!;
      const nz = restNormals[i3 + 2]!;
      const ncx = ry * nz - rz * ny + rw * nx;
      const ncy = rz * nx - rx * nz + rw * ny;
      const ncz = rx * ny - ry * nx + rw * nz;
      outNormals[i3] = nx + 2 * (ry * ncz - rz * ncy);
      outNormals[i3 + 1] = ny + 2 * (rz * ncx - rx * ncz);
      outNormals[i3 + 2] = nz + 2 * (rx * ncy - ry * ncx);
    }
  }
}

/**
 * Convenience helper applying Dual-Quaternion Skinning directly to a Three.js BufferGeometry.
 */
export function skinBufferGeometryDualQuaternion(
  geometry: BufferGeometry,
  restPositions: Float32Array,
  restNormals: Float32Array | null,
  boneDQs: readonly DualQuaternion[],
): void {
  const posAttr = geometry.getAttribute('position');
  const normAttr = geometry.getAttribute('normal');
  const idxAttr = geometry.getAttribute('skinIndex');
  const wgtAttr = geometry.getAttribute('skinWeight');
  if (!posAttr || !idxAttr || !wgtAttr) return;

  skinVerticesDualQuaternion(
    restPositions,
    restNormals,
    idxAttr.array as Uint16Array | Uint32Array,
    wgtAttr.array as Float32Array,
    boneDQs,
    posAttr.array as Float32Array,
    normAttr ? (normAttr.array as Float32Array) : undefined,
  );
  posAttr.needsUpdate = true;
  if (normAttr) normAttr.needsUpdate = true;
}
