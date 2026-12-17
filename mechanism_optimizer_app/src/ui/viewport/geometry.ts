// Small geometric helpers for drawing body skeletons. The skeleton rule itself
// lives in the core, where the clearance check uses the same bars.
export { finite3, hull2, mst, skeleton, symEig3, type Skeleton } from '../../core/shape';

/** 1, 2 or 5 times a power of ten, near x. */
export function niceStep(x: number): number {
  if (!(x > 0) || !Number.isFinite(x)) return 1;
  const e = Math.pow(10, Math.floor(Math.log10(x)));
  const f = x / e;
  return (f < 1.5 ? 1 : f < 3.5 ? 2 : f < 7.5 ? 5 : 10) * e;
}
