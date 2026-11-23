/**
 * Controls for splat-capture.js, shared by the cockpit's Capture menu and desktop.html.
 * Expects the elements chk-cam-colour, btn-capture, btn-capture-clear, btn-capture-folder,
 * btn-capture-zip and capture-info in the page.
 */

const $ = (id) => document.getElementById(id);

export function wireCaptureUi({ capture, layers, available = () => true, unavailableNote = '', show3D = () => {} }) {
  const chk = $('chk-cam-colour');
  const btnRec = $('btn-capture');
  const btnClear = $('btn-capture-clear');
  const btnFolder = $('btn-capture-folder');
  const btnZip = $('btn-capture-zip');
  const info = $('capture-info');
  let note = '';

  if (!globalThis.showDirectoryPicker) {
    btnFolder.disabled = true;
    btnFolder.title = 'Saving into a folder needs Chrome or Edge; use the .zip here';
  }

  chk.checked = Boolean(layers.camColour);
  chk.addEventListener('change', () => {
    layers.camColour = chk.checked;
    if (chk.checked) show3D();
  });
  btnRec.addEventListener('click', async () => {
    if (capture.recording) {
      await capture.stop();
    } else {
      capture.start();
      // Colours come with it: the points are the splat's starting cloud
      if (!layers.camColour) { layers.camColour = true; chk.checked = true; show3D(); }
    }
    refresh();
  });
  btnClear.addEventListener('click', () => { capture.clear(); note = ''; refresh(); });
  btnFolder.addEventListener('click', async () => {
    try {
      await capture.chooseFolder();
      note = '';
    } catch (err) {
      if (err?.name !== 'AbortError') note = String(err.message || err);
    }
    refresh();
  });
  btnZip.addEventListener('click', async () => {
    btnZip.disabled = true;
    note = 'building the .zip…';
    refresh();
    try {
      const blob = await capture.buildZip();
      const a = document.createElement('a');
      a.href = URL.createObjectURL(blob);
      a.download = `splat-${new Date().toISOString().slice(0, 19).replace(/[:T]/g, '-')}.zip`;
      a.click();
      setTimeout(() => URL.revokeObjectURL(a.href), 10000);
      note = `saved ${(blob.size / 1e6).toFixed(1)} MB`;
    } catch (err) {
      note = String(err.message || err);
    }
    btnZip.disabled = false;
    refresh();
  });

  function refresh() {
    const ok = available();
    const s = capture.summary();
    btnRec.textContent = capture.recording ? 'Stop capture' : 'Start capture';
    btnRec.classList.toggle('recording', capture.recording);
    btnRec.disabled = !ok && !capture.recording;
    chk.disabled = !ok;
    if (!ok) { info.textContent = unavailableNote; return; }
    const parts = [
      `${s.keyframes} frames`,
      `${s.points.toLocaleString()} points`,
      `${s.floorCells.toLocaleString()} floor cells`,
    ];
    if (s.folder) parts.push(`→ ${s.folder}${s.pendingWrites ? ` (writing ${s.pendingWrites})` : ''}`);
    info.textContent = parts.join(' · ') + (s.error ? ` · error: ${s.error}` : '') + (note ? ` · ${note}` : '');
  }
  setInterval(refresh, 500);
  refresh();

  return {
    /** Colour / capture work is wanted this tick. */
    active: () => available() && (capture.recording || Boolean(layers.camColour)),
    refresh,
  };
}
