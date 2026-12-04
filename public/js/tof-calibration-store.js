import { LAYOUT } from './vehicle-spec.js';
import { validTofCalibration } from './tof8x8.js';

const KEY = 'carpresence.tof8Cal.phone.v1';
const currentBase = () => ({ heightM: LAYOUT.tof8x8Z, pitchDownRad: LAYOUT.tof8x8PitchDownRad });

export function saveTofCalibration(cal, storage = localStorage) {
  storage.setItem(KEY, JSON.stringify({ ...cal, mountBase: currentBase() }));
}

// Saved trims are relative to vehicle-spec. Preserve the absolute calibrated mount
// when replacing the old 44 mm / level estimate with the measured truck geometry.
export function loadTofCalibration(storage = localStorage) {
  const saved = JSON.parse(storage.getItem(KEY));
  if (!validTofCalibration(saved)) return null;
  // The recorded truck fit uniquely identifies the known pre-measurement trim.
  // Unmarked zero/other trims may already have been reset on the updated laptop;
  // do not guess an old base and undo that operator adjustment.
  const knownOldFit = Math.abs(saved.pitchDeg + 6.9) < 1e-6 && Math.abs(saved.offsetMm - 9) < 1e-6;
  const base = saved.mountBase || (knownOldFit ? { heightM: .044, pitchDownRad: 0 } : currentBase());
  if (!Number.isFinite(base.heightM) || !Number.isFinite(base.pitchDownRad)) return null;
  const cal = { yawDeg: saved.yawDeg, fovDeg: saved.fovDeg, autoFov: saved.autoFov, rollDeg: saved.rollDeg ?? 0,
    offsetMm: saved.offsetMm + (base.heightM - LAYOUT.tof8x8Z)*1000,
    pitchDeg: saved.pitchDeg + (LAYOUT.tof8x8PitchDownRad - base.pitchDownRad)*180/Math.PI };
  if (!validTofCalibration(cal)) return null;
  saveTofCalibration(cal, storage);
  return cal;
}
