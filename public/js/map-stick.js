/**
 * The on-screen stick with the map locked (compass on Map): the stick points the way to travel
 * on the screen, not up-is-forward steering. Its screen direction is turned into a map heading
 * through the view's yaw, and steering + throttle head the truck that way: forwards, or in
 * reverse when the way is behind it (with hysteresis so it doesn't hunt between the two).
 */
import { steeringForCurvature } from './navigation.js';

const wrap = (a) => Math.atan2(Math.sin(a), Math.cos(a));
const DEAD = 0.08;
const TO_REVERSE = (125 * Math.PI) / 180; // forward → reverse once the way is this far behind
const TO_FORWARD = (55 * Math.PI) / 180;  // reverse → forward once it is this close ahead
const START_FORWARD = (100 * Math.PI) / 180; // from rest: forward unless clearly behind
const TURN_M = 0.25; // heading error is closed over about this distance (curvature = error / TURN_M)

/**
 * sx, sy: stick, right / up (−1..1). viewYaw: the map view's rotation (world heading viewYaw + π/2
 * points up the screen). theta: the truck's heading. gear: the last call's gear (1, −1 or null).
 * Returns { steering, throttle, gear } (steering + = right, as the stick).
 */
export function mapRelativeStick(sx, sy, viewYaw, theta, gear, veh) {
  const m = Math.min(1, Math.hypot(sx, sy));
  if (m < DEAD) return { steering: 0, throttle: 0, gear: null };
  const c = Math.cos(viewYaw), s = Math.sin(viewYaw);
  const heading = Math.atan2(sx * s + sy * c, sx * c - sy * s);
  const e = wrap(heading - theta);
  if (gear === 1 && Math.abs(e) > TO_REVERSE) gear = -1;
  else if (gear === -1 && Math.abs(e) < TO_FORWARD) gear = 1;
  else if (gear !== 1 && gear !== -1) gear = Math.abs(e) <= START_FORWARD ? 1 : -1;
  // Reversing: the tail is what points the way; θ̇ = v·k with v < 0, so the curvature flips
  const err = gear === 1 ? e : wrap(e - Math.PI);
  const k = (gear === 1 ? err : -err) / TURN_M;
  // Slow down while still turning towards the way, but keep rolling so the turn happens
  const speed = m * Math.max(0.35, Math.cos(err));
  return { steering: steeringForCurvature(k, veh), throttle: gear * speed, gear };
}
