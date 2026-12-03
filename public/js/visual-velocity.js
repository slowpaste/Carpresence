// Ground-conditioned velocity is a motion observation, never proof of floor geometry.
// Neighbouring corners on one object must not count as independent scene support.
const median = values => {
  const sorted = [...values].sort((a, b) => a - b), n = sorted.length;
  return n % 2 ? sorted[n >> 1] : (sorted[n / 2 - 1] + sorted[n / 2]) / 2;
};

export function visualVelocity(samples, width, predictedVelocity, variance) {
  const result = { accepted: false, reason: 'few-tracks', candidates: samples.length, inliers: 0, velocity: null, sigma: null };
  if (samples.length < 4) return result;
  const velocity = median(samples.map(s => s.velocity));
  const sigma = 1.4826 * median(samples.map(s => Math.abs(s.velocity - velocity)));
  Object.assign(result, { velocity, sigma });
  // A broad distribution is unresolved parallax/attitude/tracking, not a precise mean.
  if (sigma > .08 + .4 * Math.abs(velocity)) return { ...result, reason: 'dispersion' };
  const inliers = samples.filter(s => Math.abs(s.velocity - velocity) <= Math.max(.04, 2.5 * sigma));
  result.inliers = inliers.length;
  if (inliers.length < 4 || inliers.length < samples.length * .7) return { ...result, reason: 'mixed-motion' };
  const columns = new Set(inliers.map(s => Math.min(3, Math.max(0, Math.floor(s.x * 4 / width)))));
  const depths = new Set(inliers.map(s => Math.min(2, Math.max(0, Math.floor(s.range / .35)))));
  if (columns.size < 2 || depths.size < 2) return { ...result, reason: 'local-support' };
  // Do not divide systematic plane/attitude uncertainty by the number of corners.
  const measurementVariance = .035 + sigma * sigma;
  const innovation = velocity - predictedVelocity;
  if (Math.abs(innovation) > 3 * Math.sqrt(Math.max(0, variance) + measurementVariance)) {
    return { ...result, reason: 'innovation' };
  }
  return { ...result, accepted: true, reason: 'accepted', measurementVariance };
}
