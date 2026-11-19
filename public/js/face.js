/**
 * Truck screen (runs full-screen in the phone app, facing the room): shows the operator's webcam
 * and plays their voice on the speaker, and sends the phone's microphone back to them.
 * The answering side of TruckCall (call.js); the phone app routes call_* messages, tagging
 * operator → face messages with `from` and delivering face → operator messages by `to`.
 */

const remote = document.getElementById('remote');
const addr = document.getElementById('addr');
const sub = document.getElementById('sub');

let ws = null;
let pc = null;
let peer = null; // operator id in the call
let mic = null;

function send(msg) {
  if (ws && ws.readyState === WebSocket.OPEN) ws.send(JSON.stringify(msg));
}

function setInCall(on) {
  document.body.classList.toggle('in-call', on);
  window.Android?.setInCall?.(on); // hides the native control panel
}

/** What the operator is sending: camera off shows a placeholder, mic off shows in the badge. */
function setRemoteMedia(m) {
  document.body.classList.toggle('cam-off', m.video === false);
  document.getElementById('badge').textContent = m.audio === false ? '● live · operator muted' : '● live';
}

function endCall(notify = true) {
  if (notify && peer !== null) send({ type: 'call_end', to: peer });
  pc?.close();
  pc = null;
  peer = null;
  remote.srcObject = null;
  // Release the microphone so Android leaves call-audio mode between calls
  mic?.getTracks().forEach((t) => t.stop());
  mic = null;
  setInCall(false);
}

async function onOffer(msg) {
  if (pc && peer !== msg.from) {
    send({ type: 'call_busy', to: msg.from });
    return;
  }
  endCall(false);
  peer = msg.from;
  setRemoteMedia(msg);
  // The operator sends its ICE servers (STUN/TURN from the relay) when calling over the internet
  pc = new RTCPeerConnection({ iceServers: Array.isArray(msg.iceServers) ? msg.iceServers : [] });
  const myPc = pc;
  pc.ontrack = (ev) => {
    remote.srcObject = ev.streams[0] || new MediaStream([ev.track]);
    remote.play().catch(() => {});
    setInCall(true);
  };
  pc.onicecandidate = (ev) => { if (ev.candidate) send({ type: 'call_ice', to: peer, candidate: ev.candidate }); };
  pc.onconnectionstatechange = () => {
    if (myPc === pc && (pc.connectionState === 'failed' || pc.connectionState === 'closed')) endCall();
  };
  try {
    if (!mic || mic.getAudioTracks().every((t) => t.readyState === 'ended')) {
      mic = await navigator.mediaDevices.getUserMedia({
        audio: { echoCancellation: true, noiseSuppression: true, autoGainControl: true },
        video: false, // the front camera belongs to the truck's video feed and SLAM
      });
    }
    await pc.setRemoteDescription(msg.sdp);
    const audioTr = pc.getTransceivers().find((t) => t.receiver.track.kind === 'audio');
    if (audioTr) {
      await audioTr.sender.replaceTrack(mic.getAudioTracks()[0]);
      audioTr.direction = 'sendrecv';
    } else {
      pc.addTrack(mic.getAudioTracks()[0], mic);
    }
    const answer = await pc.createAnswer();
    await pc.setLocalDescription(answer);
    send({ type: 'call_answer', to: peer, sdp: pc.localDescription });
  } catch (err) {
    console.error('call failed', err);
    endCall();
  }
}

function connect() {
  ws = new WebSocket(`${location.protocol === 'https:' ? 'wss:' : 'ws:'}//${location.host}/ws?role=face`);
  ws.onmessage = async (ev) => {
    let msg;
    try { msg = JSON.parse(ev.data); } catch { return; }
    if (msg.type === 'call_offer') await onOffer(msg);
    else if (msg.type === 'call_ice' && pc && msg.from === peer && msg.candidate) await pc.addIceCandidate(msg.candidate).catch(() => {});
    else if (msg.type === 'call_end' && msg.from === peer) endCall(false);
    else if (msg.type === 'call_media' && msg.from === peer) setRemoteMedia(msg);
    else if (msg.type === 'phone_status') showStatus(msg.data);
  };
  ws.onclose = () => { endCall(false); setTimeout(connect, 1000); };
}

const qrImg = document.getElementById('qr');
let qrUrl = null;

/** Scannable cockpit address (the HTTPS one, so calls work). Redrawn only when it changes. */
function showQr(url) {
  if (url === qrUrl) return;
  qrUrl = url;
  if (!url || typeof window.qrcode !== 'function') { qrImg.classList.remove('ready'); return; }
  const qr = window.qrcode(0, 'M');
  qr.addData(url);
  qr.make();
  qrImg.src = qr.createDataURL(8, 4); // 4-module quiet zone on white
  qrImg.classList.add('ready');
}

function showStatus(s) {
  const ips = s.server?.addresses || [];
  const port = s.server?.httpsPort || s.server?.port || 8443;
  const scheme = s.server?.httpsPort ? 'https' : 'http';
  const urls = ips.map((ip) => `${scheme}://${ip}:${port}/`);
  // Logged into the internet relay: that address works from anywhere, so the QR code points there
  if (s.relay?.state === 'ONLINE' && s.relay.url) urls.unshift(`${s.relay.url}/`);
  addr.textContent = urls.length ? urls.join('\n') : 'No Wi-Fi — connect the phone to a network';
  showQr(urls[0] || null);
  const ble = s.ble?.state === 'READY' ? 'truck connected' : `truck: ${String(s.ble?.state || 'off').toLowerCase()}`;
  const ops = s.clients?.operators || 0;
  sub.textContent = `Scan or open the address to drive and call (accept the certificate warning once)\n${ble} · ${ops} operator${ops === 1 ? '' : 's'} watching`;
}

connect();
