import { Vector3 } from 'three';

/**
 * Second-Order Spring-Damper Dynamics (f, ζ, r parameterization) for procedural animation,
 * camera damping, and organic secondary motion (ears, antennae, tails, feathers).
 *
 * - `f` (frequency, Hz): speed of response
 * - `zeta` (damping ratio): <1 underdamped bounce, 1 critically damped, >1 overdamped
 * - `r` (initial response): 0 smooth start, 1 immediate, >1 overshoot anticipation, <0 anticipation dip
 *
 * Includes pole-matched stability clamping so large dt spikes never diverge.
 */
export class SecondOrderScalar {
  private xp: number;
  private y: number;
  private yd: number;
  private k1 = 0;
  private k2 = 0;
  private k3 = 0;

  constructor(f: number, zeta: number, r: number, initialValue = 0) {
    this.xp = initialValue;
    this.y = initialValue;
    this.yd = 0;
    this.configure(f, zeta, r);
  }

  configure(f: number, zeta: number, r: number): void {
    const safeF = Math.max(1e-3, f);
    const piF = Math.PI * safeF;
    this.k1 = zeta / piF;
    this.k2 = 1 / (4 * piF * piF);
    this.k3 = (r * zeta) / (2 * piF);
  }

  reset(value: number): void {
    this.xp = value;
    this.y = value;
    this.yd = 0;
  }

  get value(): number {
    return this.y;
  }

  get velocity(): number {
    return this.yd;
  }

  update(dt: number, target: number, targetVelocity?: number): number {
    if (dt <= 0) return this.y;
    const xd = targetVelocity ?? (target - this.xp) / dt;
    this.xp = target;

    const k2Stable = Math.max(this.k2, (dt * dt) / 2 + (dt * this.k1) / 2, dt * this.k1);
    this.y += dt * this.yd;
    this.yd += (dt * (target + this.k3 * xd - this.y - this.k1 * this.yd)) / k2Stable;
    return this.y;
  }
}

/**
 * Zero-allocation 3D Second-Order Spring-Damper Dynamics.
 */
export class SecondOrderVector3 {
  readonly value = new Vector3();
  readonly velocity = new Vector3();
  private readonly xp = new Vector3();
  private readonly xd = new Vector3();
  private k1 = 0;
  private k2 = 0;
  private k3 = 0;

  constructor(f: number, zeta: number, r: number, initial = new Vector3()) {
    this.value.copy(initial);
    this.xp.copy(initial);
    this.configure(f, zeta, r);
  }

  configure(f: number, zeta: number, r: number): void {
    const safeF = Math.max(1e-3, f);
    const piF = Math.PI * safeF;
    this.k1 = zeta / piF;
    this.k2 = 1 / (4 * piF * piF);
    this.k3 = (r * zeta) / (2 * piF);
  }

  reset(initial: Vector3): void {
    this.value.copy(initial);
    this.xp.copy(initial);
    this.velocity.set(0, 0, 0);
  }

  update(dt: number, target: Vector3, out = this.value): Vector3 {
    if (dt <= 0) return out.copy(this.value);
    const invDt = 1 / dt;
    this.xd.subVectors(target, this.xp).multiplyScalar(invDt);
    this.xp.copy(target);

    const k2Stable = Math.max(this.k2, (dt * dt) / 2 + (dt * this.k1) / 2, dt * this.k1);
    const invK2 = dt / k2Stable;

    this.value.addScaledVector(this.velocity, dt);
    this.velocity.x += (target.x + this.k3 * this.xd.x - this.value.x - this.k1 * this.velocity.x) * invK2;
    this.velocity.y += (target.y + this.k3 * this.xd.y - this.value.y - this.k1 * this.velocity.y) * invK2;
    this.velocity.z += (target.z + this.k3 * this.xd.z - this.value.z - this.k1 * this.velocity.z) * invK2;
    return out === this.value ? this.value : out.copy(this.value);
  }
}
