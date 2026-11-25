import { Honker } from './honk.js';
/**
 * Truck screen (runs full-screen in the phone app, facing the room): shows the operator's webcam
 * and plays their voice on the speaker, and sends the phone's microphone back to them.
 * The answering side of TruckCall (call.js); the phone app routes call_* messages, tagging
 * operator → face messages with `from` and delivering face → operator messages by `to`.
 */

import { ICON } from './icons.js';
import { AgentFace } from './agent-face.js';

const remote = document.getElementById('remote');
const addr = document.getElementById('addr');
const sub = document.getElementById('sub');

let ws = null;
let pc = null;
let peer = null; // operator id in the call
let mic = null;
let upCam = null;   // the NX1's top (selfie) camera, sent to the operator while they switch it on
let videoTr = null; // the call's video transceiver: operator's webcam in, top camera out
let pendingIce = [];  // caller's ICE candidates that arrived before its offer was set

function send(msg) {
  if (ws && ws.readyState === WebSocket.OPEN) ws.send(JSON.stringify(msg));
}

function setInCall(on) {
  document.body.classList.toggle('in-call', on);
  window.Android?.setInCall?.(on); // hides the native control panel
}

// Operator's webcam off: a head-and-shoulders silhouette in its place (the screen's sway still
// moves it, so the truck keeps its driver)
document.getElementById('camoff').innerHTML = `
  <svg class="silhouette" viewBox="0 0 200 160" preserveAspectRatio="xMidYMax meet" aria-hidden="true">
    <defs>
      <radialGradient id="sil-g" cx="50%" cy="35%" r="70%">
        <stop offset="0" stop-color="#475569"/><stop offset="1" stop-color="#1e293b"/>
      </radialGradient>
    </defs>
    <path fill="url(#sil-g)" d="M100 22c-19 0-33 15-33 36 0 14 6 26 15 33l-2 9c-26 5-47 19-53 40-1 4-1 8-1 20h148c0-12 0-16-1-20-6-21-27-35-53-40l-2-9c9-7 15-19 15-33 0-21-14-36-33-36z"/>
  </svg>`;
document.getElementById('badge-mute').innerHTML = ICON.micOff;

/** What the operator is sending: camera off shows a placeholder, mic off shows in the badge. */
function setRemoteMedia(m) {
  document.body.classList.toggle('cam-off', m.video === false);
  document.getElementById('badge-mute').hidden = m.audio !== false;
}

function endCall(notify = true) {
  if (notify && peer !== null) send({ type: 'call_end', to: peer });
  pc?.close();
  pc = null;
  peer = null;
  remote.srcObject = null;
  stopUpCam();
  videoTr = null;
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
  pendingIce = [];
  setRemoteMedia(msg);
  // The operator sends its ICE servers (STUN/TURN from the relay) when calling over the internet
  pc = new RTCPeerConnection({ iceServers: Array.isArray(msg.iceServers) ? msg.iceServers : [] });
  const myPc = pc;
  // Every incoming track (the operator's voice and webcam) goes into one stream on the <video>:
  // replacing it per track used to keep only the last one, which dropped the voice
  const incoming = new MediaStream();
  remote.srcObject = incoming;
  pc.ontrack = (ev) => {
    if (!incoming.getTracks().includes(ev.track)) incoming.addTrack(ev.track);
    console.log(`call: operator ${ev.track.kind} track in; playing ${incoming.getAudioTracks().length} audio + ${incoming.getVideoTracks().length} video`);
    remote.play().catch(() => {});
    setInCall(true);
  };
  pc.onicecandidate = (ev) => { if (ev.candidate) send({ type: 'call_ice', to: peer, candidate: ev.candidate }); };
  pc.onconnectionstatechange = () => {
    if (myPc === pc && (pc.connectionState === 'failed' || pc.connectionState === 'closed')) endCall();
  };
  try {
    // The offer first, then the microphone (slow to open on this phone): the caller's ICE
    // candidates arrive right behind the offer, and any that came before the remote description
    // was set used to be rejected, so over the internet (TURN needs them for its permissions)
    // the call never connected. Early ones are kept and added once the offer is in.
    await pc.setRemoteDescription(msg.sdp);
    if (myPc !== pc) return;
    for (const c of pendingIce.splice(0)) await pc.addIceCandidate(c).catch(() => {});
    if (!mic || mic.getAudioTracks().every((t) => t.readyState === 'ended')) {
      mic = await navigator.mediaDevices.getUserMedia({
        audio: { echoCancellation: true, noiseSuppression: true, autoGainControl: true },
        video: false, // the top camera only opens when the operator asks (setUpCam)
      });
    }
    if (myPc !== pc) return; // hung up while the microphone opened
    const audioTr = pc.getTransceivers().find((t) => t.receiver.track.kind === 'audio');
    if (audioTr) {
      await audioTr.sender.replaceTrack(mic.getAudioTracks()[0]);
      audioTr.direction = 'sendrecv';
    } else {
      pc.addTrack(mic.getAudioTracks()[0], mic);
    }
    // Video goes both ways but sends nothing until the operator turns the top camera on
    // (replaceTrack later needs no renegotiation)
    videoTr = pc.getTransceivers().find((t) => t.receiver.track.kind === 'video') || null;
    if (videoTr) videoTr.direction = 'sendrecv';
    const answer = await pc.createAnswer();
    await pc.setLocalDescription(answer);
    send({ type: 'call_answer', to: peer, sdp: pc.localDescription });
  } catch (err) {
    console.error('call failed', err);
    endCall();
  }
}

function stopUpCam() {
  const had = Boolean(upCam);
  upCam?.getTracks().forEach((t) => t.stop());
  upCam = null;
  if (had) setTimeout(() => window.Android?.setMainCamera?.(true), 300); // driving camera back
}

/**
 * The NX1 opens one camera at a time: ask the app to release the main (driving) camera, then
 * open the top one, retrying while the main one is still closing.
 */
async function openTopCamera() {
  window.Android?.setMainCamera?.(false);
  let last;
  for (let i = 0; i < 8; i++) {
    await new Promise((r) => setTimeout(r, i ? 350 : 250));
    try {
      return await navigator.mediaDevices.getUserMedia({
        video: { facingMode: 'user', width: { ideal: 640 }, height: { ideal: 480 }, frameRate: { ideal: 20 } },
        audio: false,
      });
    } catch (err) { last = err; if (err.name !== 'NotReadableError' && err.name !== 'AbortError') break; }
  }
  window.Android?.setMainCamera?.(true);
  throw last;
}

/** Operator toggles the top camera (people standing over the truck). The main camera stays on driving. */
async function setUpCam(on) {
  const reply = (extra = {}) => send({ type: 'call_upcam_state', to: peer, on: Boolean(upCam), ...extra });
  if (!pc || !videoTr) { reply({ error: 'no video in this call' }); return; }
  try {
    if (on && !upCam) {
      upCam = await openTopCamera();
      await videoTr.sender.replaceTrack(upCam.getVideoTracks()[0]);
    } else if (!on && upCam) {
      await videoTr.sender.replaceTrack(null);
      stopUpCam(); // releases the camera
    }
    reply();
  } catch (err) {
    stopUpCam();
    reply({ error: err.name === 'NotReadableError' ? 'the phone could not open its top camera' : (err.message || err.name) });
  }
}

// Honk from an operator: synthesised here, on the phone's loudspeaker
let honker = null;
async function honk(seed) {
  try {
    honker = honker || new Honker(new AudioContext());
    honker.ctx.resume?.();
    await honker.play(Number.isFinite(seed) ? seed : undefined, 0.9); // stacks, up to MAX_HONK_VOICES at once
  } catch (err) { console.error('honk', err); }
}

function connect() {
  ws = new WebSocket(`${location.protocol === 'https:' ? 'wss:' : 'ws:'}//${location.host}/ws?role=face`);
  ws.onmessage = async (ev) => {
    let msg;
    try { msg = JSON.parse(ev.data); } catch { return; }
    if (msg.type === 'call_offer') await onOffer(msg);
    else if (msg.type === 'call_ice' && pc && msg.from === peer && msg.candidate) {
      if (pc.remoteDescription) await pc.addIceCandidate(msg.candidate).catch(() => {});
      else pendingIce.push(msg.candidate); // the offer is still being set up: added right after
    }
    else if (msg.type === 'call_end' && msg.from === peer) endCall(false);
    else if (msg.type === 'call_media' && msg.from === peer) setRemoteMedia(msg);
    else if (msg.type === 'call_upcam' && msg.from === peer) await setUpCam(Boolean(msg.on));
    else if (msg.type === 'phone_status') showStatus(msg.data);
    else if (msg.type === 'honk') honk(msg.seed);
    else if (msg.type === 'agent_face') agentFace.onMessage(msg);
  };
  ws.onclose = () => { endCall(false); setTimeout(connect, 1000); };
}

function showStatus(s) {
  const ips = s.server?.addresses || [];
  const port = s.server?.httpsPort || s.server?.port || 8443;
  const scheme = s.server?.httpsPort ? 'https' : 'http';
  const urls = ips.map((ip) => `${scheme}://${ip}:${port}/`);
  // Logged into the internet relay: that address works from anywhere, so list it first
  if (s.relay?.state === 'ONLINE' && s.relay.url) urls.unshift(`${s.relay.url}/`);
  addr.textContent = urls.length ? urls.join('\n') : 'No Wi-Fi — connect the phone to a network';
  const ble = s.ble?.state === 'READY' ? 'truck connected' : `truck: ${String(s.ble?.state || 'off').toLowerCase()}`;
  const ops = s.clients?.operators || 0;
  sub.textContent = `Scan or open the address to drive and call (accept the certificate warning once)\n${ble} · ${ops} operator${ops === 1 ? '' : 's'} watching`;
}

// The AI agent's dot face, speech / thought bubbles and recording dot. While it shows, the
// phone hides its QR screen; a tap on the face brings the QR back for 20 s.
const agentFace = new AgentFace(document.getElementById('agent'), {
  send,
  native: window.Android || null,
  onShown(on) {
    document.body.classList.toggle('agent', on);
    window.Android?.setAgent?.(on);
  },
});
document.getElementById('agent').addEventListener('click', () => window.Android?.peekQr?.());

connect();
