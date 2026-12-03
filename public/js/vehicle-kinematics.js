import { SPEC } from './vehicle-spec.js';

// Body pose is the ground point under the wheelbase midpoint. Longitudinal speed
// is still measured along body x; the midpoint also moves laterally while turning.
export const MIDPOINT_OFFSET_M = SPEC.wheelbaseM / 2;
export const KINEMATICS_VERSION = 'wheelbase-midpoint-v1';
export function advanceMidpoint(x, y, theta, travel, yaw, offset = MIDPOINT_OFFSET_M, out = []) {
  const half = yaw / 2, scale = Math.abs(half) < 1e-8 ? 1 : Math.sin(half) / half;
  const next = theta + yaw;
  out[0] = x + travel * scale * Math.cos(theta + half) + offset * (Math.cos(next) - Math.cos(theta));
  out[1] = y + travel * scale * Math.sin(theta + half) + offset * (Math.sin(next) - Math.sin(theta));
  out[2] = next;
  return out;
}

/** A single steering arc from the midpoint to a body-frame target, if realizable. */
export function midpointGoalArc(x, y, dir, maxCurvature, offset = MIDPOINT_OFFSET_M) {
  const chord = Math.hypot(x, y), den = x * x + y * y + 2 * offset * x;
  if (dir * x <= .005 || chord < 1e-8) return null;
  if (Math.abs(y) < 1e-10) return { k: 0, distance: chord };
  if (Math.abs(den) < 1e-12) return null;
  const k = 2 * y / den;
  if (Math.abs(k) > maxCurvature + 1e-8) return null;
  if (Math.abs(k) < 1e-8) return { k: 0, distance: chord };
  let angle = Math.atan2(offset * y * k * k + x * k, offset * x * k * k + offset * offset * k * k - y * k + 1);
  if (angle * dir * k < 0) angle += Math.sign(dir * k) * 2 * Math.PI;
  const distance = Math.abs(angle / k);
  if (distance > Math.max(.2, chord * 3)) return null;
  const p = advanceMidpoint(0, 0, 0, dir * distance, angle, offset);
  return Math.hypot(p[0] - x, p[1] - y) < 1e-6 ? { k, distance } : null;
}
