/** Display only: distance changes the circle radius, never the measured point position. */
export function drawTofZoneOverlay(ctx, zones, vx, vy, vw, vh) {
  if (!zones?.length) return;
  ctx.save();
  for (const z of zones) {
    if (!(Number.isFinite(z.distM) && z.distM > 0) ||
      ![z.uNorm,z.vNorm,z.wNorm,z.hNorm].every(Number.isFinite)) continue;
    const cx = vx + z.uNorm * vw, cy = vy + z.vNorm * vh;
    // Near returns fill their projected cell; distant returns shrink toward a small dot.
    const cellRadius = Math.max(6,.46*Math.min(z.wNorm*vw,z.hNorm*vh));
    const radius = Math.max(2.5,cellRadius*Math.sqrt(.12/Math.max(.12,z.distM)));
    ctx.beginPath();ctx.arc(cx,cy,radius,0,Math.PI*2);
    ctx.fillStyle = z.isObstacle ? 'rgba(249, 115, 22, 0.28)' : 'rgba(13, 148, 136, 0.07)';
    ctx.strokeStyle = z.isObstacle ? 'rgba(251, 146, 60, 0.88)' : 'rgba(45, 212, 191, 0.32)';
    ctx.lineWidth = z.isObstacle ? 1.5 : 1;
    ctx.fill();ctx.stroke();
  }
  ctx.restore();
}
