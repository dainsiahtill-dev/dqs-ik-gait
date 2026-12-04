export interface GaitSample {
  forward: number;
  lift: number;
  contact: boolean;
}
/** Body-local periodic foot path. In stance the foot travels backwards at a
 * constant speed. The swing matches that velocity at both ends with zero lift velocity. */
export function sampleGaitCycle(
  cycles: number,
  stride: number,
  height: number,
  duty = 0.55,
  offset = 0,
): GaitSample {
  if (![cycles, stride, height, duty, offset].every(Number.isFinite) || !(duty > 0 && duty < 1) || height < 0)
    throw new RangeError('Invalid gait cycle');
  const phase = cycles + offset - Math.floor(cycles + offset);
  if (phase < duty) return { forward: stride * (0.5 - phase / duty), lift: 0, contact: true };
  const t = (phase - duty) / (1 - duty),
    blend = t * t * (3 - 2 * t),
    speed = (-stride * (1 - duty)) / duty;
  return {
    forward: stride * (blend - 0.5) + speed * t * (1 - t) * (1 - 2 * t),
    lift: 16 * height * t * t * (1 - t) * (1 - t),
    contact: false,
  };
}
