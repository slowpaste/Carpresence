/**
 * Telepresence call, operator side: the operator's webcam + microphone go to the truck's screen
 * and speaker (public/face.html in the phone app), and the truck's microphone comes back here.
 * WebRTC peer-to-peer; signalling rides the cockpit's WebSocket as call_* messages, which the
 * phone app routes between this operator and its face page.
 *
 * Browsers only allow the webcam on a secure origin: open the cockpit as https://<phone-ip>:8443/
 * (self-signed certificate) or through localhost.
 */

const VIDEO = { width: { ideal: 640 }, height: { ideal: 480 }, frameRate: { ideal: 24 } };

export class TruckCall {
  /** @param {(msg: object) => boolean} send  posts a JSON message on the cockpit WebSocket */
  constructor(send, { onState = () => {} } = {}) {
    this.send = send;
    this.onState = onState;
    this.pc = null;
    this.local = null;
    this.state = 'idle'; // idle | calling | connected | error
    this.message = '';
    // What the operator sends. Chosen before or during a call; kept between calls.
    this.micOn = true;
    this.camOn = true;
    this.audio = new Audio();
    this.audio.autoplay = true;
    this.selfView = null; // optional <video> for the operator's own picture
    this.previewing = false; // webcam on locally only, to check framing before calling
    this.previewStream = null;
    // The truck's top camera (people above it): on demand during a call
    this.upOn = false;
    this.upPending = false;
    this.upView = null; // optional <video>
    this.upStream = null;
  }

  /** Ask the truck to send (or stop) its top camera. */
  setUpCam(on) {
    if (!this.pc) return;
    this.upPending = true;
    this.send({ type: 'call_upcam', on });
    this.onState(this);
  }

  /** Webcam to the self view only (nothing is sent), to line yourself up before a call. */
  async togglePreview() {
    if (this.previewing) { this.stopPreview(); return; }
    if (this.active) return; // the call already shows the self view
    if (!navigator.mediaDevices?.getUserMedia) {
      this._set('error', window.isSecureContext ? 'no camera API in this browser' : 'needs https:// for the webcam');
      return;
    }
    try {
      this.previewStream = await navigator.mediaDevices.getUserMedia({ video: VIDEO });
      this.previewing = true;
      if (this.selfView) this.selfView.srcObject = this.previewStream;
      this.onState(this);
    } catch (err) {
      this._set('error', err.name === 'NotFoundError' ? 'no webcam found' : err.name === 'NotAllowedError' ? 'webcam permission denied' : err.message);
      setTimeout(() => { if (this.state === 'error') this._set('idle'); }, 6000);
    }
  }

  stopPreview() {
    this.previewStream?.getTracks().forEach((t) => t.stop());
    this.previewStream = null;
    if (this.previewing && this.selfView && !this.local) this.selfView.srcObject = null;
    this.previewing = false;
    this.onState(this);
  }

  get active() { return this.state === 'calling' || this.state === 'connected'; }

  _set(state, message = '') {
    this.state = state;
    this.message = message;
    this.onState(this);
  }

  async start() {
    if (this.active) return;
    if (!navigator.mediaDevices?.getUserMedia) {
      this._set('error', window.isSecureContext ? 'no camera/microphone API' : 'needs https:// (port 8443) for the webcam');
      return;
    }
    try {
      this.stopPreview(); // hand the webcam over to the call
      this._set('calling', 'starting webcam…');
      this.local = await navigator.mediaDevices.getUserMedia({
        video: VIDEO,
        audio: { echoCancellation: true, noiseSuppression: true, autoGainControl: true },
      });
      this._applyMedia();
      if (this.selfView) this.selfView.srcObject = this.local;
      // Through the internet relay, /api/ice gives STUN/TURN servers; on the truck's own Wi-Fi none are needed
      const iceServers = await fetch('/api/ice').then((r) => (r.ok ? r.json() : {})).then((j) => j.iceServers || []).catch(() => []);
      this.iceServers = iceServers;
      const pc = new RTCPeerConnection({ iceServers });
      this.pc = pc;
      this.pendingIce = [];
      this.local.getTracks().forEach((t) => pc.addTrack(t, this.local));
      pc.ontrack = (ev) => {
        if (ev.track.kind === 'audio') {
          this.audio.srcObject = ev.streams[0] || new MediaStream([ev.track]);
          this.audio.play().catch(() => {});
        } else if (ev.track.kind === 'video') {
          // Silent until the truck switches its top camera on
          this.upStream = new MediaStream([ev.track]);
          if (this.upView) this.upView.srcObject = this.upStream;
        }
      };
      pc.onicecandidate = (ev) => { if (ev.candidate) this.send({ type: 'call_ice', candidate: ev.candidate }); };
      pc.onconnectionstatechange = () => {
        if (pc.connectionState === 'connected') this._set('connected', 'on the truck screen');
        else if (pc.connectionState === 'failed') this.hangUp('connection failed');
      };
      const offer = await pc.createOffer(); // the audio transceiver is send+receive: truck mic comes back
      await pc.setLocalDescription(offer);
      if (!this.send({ type: 'call_offer', sdp: pc.localDescription, audio: this.micOn, video: this.camOn, iceServers: this.iceServers })) this.hangUp('not connected to the truck');
      else {
        this._set('calling', 'ringing…');
        setTimeout(() => { if (this.pc === pc && this.state === 'calling') this.hangUp('no answer from the truck'); }, 15000);
      }
    } catch (err) {
      this.hangUp(err.name === 'NotAllowedError' ? 'webcam/microphone permission denied' : err.message);
    }
  }

  async onMessage(msg) {
    const pc = this.pc;
    try {
      // Only the first answer counts (a duplicate would throw "Cannot set remote answer in state stable")
      if (msg.type === 'call_answer' && pc) {
        if (pc.signalingState === 'have-local-offer') {
          await pc.setRemoteDescription(msg.sdp);
          for (const c of (this.pendingIce || []).splice(0)) await pc.addIceCandidate(c).catch(() => {});
        }
      } else if (msg.type === 'call_ice' && pc && msg.candidate) {
        // Kept until the answer is in (added before it they'd be rejected and lost)
        if (pc.remoteDescription) await pc.addIceCandidate(msg.candidate).catch(() => {});
        else (this.pendingIce || (this.pendingIce = [])).push(msg.candidate);
      }
      else if (msg.type === 'call_busy') this.hangUp('the truck is in another call', false);
      else if (msg.type === 'call_unavailable') this.hangUp('the truck screen is not running', false);
      else if (msg.type === 'call_end') this.hangUp('call ended by the truck', false);
      else if (msg.type === 'call_upcam_state') {
        this.upOn = Boolean(msg.on);
        this.upPending = false;
        if (msg.error) this.message = `top camera: ${msg.error}`;
        if (this.upView && this.upOn) this.upView.play().catch(() => {});
        this.onState(this);
      }
    } catch (err) {
      this.hangUp(err.message);
    }
  }

  setMic(on) { this.micOn = on; this._applyMedia(); }
  setCam(on) { this.camOn = on; this._applyMedia(); }

  /** Enables/disables the tracks (no renegotiation) and tells the truck screen what is off. */
  _applyMedia() {
    this.local?.getAudioTracks().forEach((t) => { t.enabled = this.micOn; });
    this.local?.getVideoTracks().forEach((t) => { t.enabled = this.camOn; });
    if (this.pc) this.send({ type: 'call_media', audio: this.micOn, video: this.camOn });
    this.onState(this);
  }

  hangUp(reason = '', notify = true) {
    if (notify && this.pc) this.send({ type: 'call_end' });
    this.pc?.close();
    this.pc = null;
    this.local?.getTracks().forEach((t) => t.stop());
    this.local = null;
    if (this.selfView) this.selfView.srcObject = null;
    this.audio.srcObject = null;
    if (this.upView) this.upView.srcObject = null;
    this.upStream = null;
    this.upOn = false;
    this.upPending = false;
    this._set(reason && reason !== 'hung up' ? 'error' : 'idle', reason);
    if (this.state === 'error') setTimeout(() => { if (this.state === 'error') this._set('idle'); }, 6000);
  }
}
