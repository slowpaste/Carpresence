/**
 * Telepresence call, operator side: the operator's webcam + microphone go to the truck's screen
 * and speaker (public/face.html in the phone app), and the truck's microphone comes back here.
 * WebRTC peer-to-peer; signalling rides the cockpit's WebSocket as call_* messages, which the
 * phone app routes between this operator and its face page.
 *
 * The cockpit calls by itself (app.js autoCall) with everything muted: the call is set up with
 * empty audio and video senders, and the microphone / webcam are only opened when unmuted (then
 * put on the sender with replaceTrack, no renegotiation) and closed again when muted, so nothing
 * is captured (no permission prompt, no webcam light) until asked. The truck's sound plays only
 * once its speaker button is on. With the webcam off, the truck screen shows a silhouette.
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
    // What the operator sends / hears: all off until turned on; kept between calls.
    this.micOn = false;
    this.camOn = false;
    this.speakerOn = false;
    this.audio = new Audio();
    this.audio.autoplay = true;
    this.audio.muted = true;
    this.micStream = null;
    this.camStream = null;
    this.retryAt = 0;      // autoCall waits until then after a failed / refused call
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
    try {
      this.stopPreview();
      this._set('calling', 'connecting…');
      // Through the internet relay, /api/ice gives STUN/TURN servers; on the truck's own Wi-Fi none are needed
      const iceServers = await fetch('/api/ice').then((r) => (r.ok ? r.json() : {})).then((j) => j.iceServers || []).catch(() => []);
      this.iceServers = iceServers;
      const pc = new RTCPeerConnection({ iceServers });
      this.pc = pc;
      this.pendingIce = [];
      // Empty senders: the microphone / webcam go on them when unmuted (replaceTrack)
      // Both in one stream, so the truck screen gets voice and picture together
      const out = new MediaStream();
      this.audioTr = pc.addTransceiver('audio', { direction: 'sendrecv', streams: [out] });
      this.videoTr = pc.addTransceiver('video', { direction: 'sendrecv', streams: [out] });
      if (this.micStream) await this.audioTr.sender.replaceTrack(this.micStream.getAudioTracks()[0]);
      if (this.camStream) await this.videoTr.sender.replaceTrack(this.camStream.getVideoTracks()[0]);
      pc.ontrack = (ev) => {
        if (ev.track.kind === 'audio') {
          this.audio.srcObject = ev.streams[0] || new MediaStream([ev.track]);
          this.audio.muted = !this.speakerOn;
          if (this.speakerOn) this.audio.play().catch(() => {});
        } else if (ev.track.kind === 'video') {
          // Silent until the truck switches its top camera on
          this.upStream = new MediaStream([ev.track]);
          if (this.upView) this.upView.srcObject = this.upStream;
        }
      };
      pc.onicecandidate = (ev) => { if (ev.candidate) this.send({ type: 'call_ice', candidate: ev.candidate }); };
      pc.onconnectionstatechange = () => {
        if (pc.connectionState === 'connected') this._set('connected', 'connected to the truck');
        else if (pc.connectionState === 'failed') this.hangUp('connection failed');
      };
      const offer = await pc.createOffer(); // the audio transceiver is send+receive: truck mic comes back
      await pc.setLocalDescription(offer);
      if (!this.send({ type: 'call_offer', sdp: pc.localDescription, audio: this.micOn, video: this.camOn, iceServers: this.iceServers })) this.hangUp('not connected to the truck');
      else {
        this._set('calling', 'connecting…');
        setTimeout(() => { if (this.pc === pc && this.state === 'calling') this.hangUp('no answer from the truck'); }, 15000);
      }
    } catch (err) {
      this.hangUp(err.message);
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
      else if (msg.type === 'call_busy') { this.hangUp('the truck is in another call', false); this.retryAt = performance.now() + 30000; }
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

  /** Opens (on) or closes (off) the microphone and puts it on the call. */
  async setMic(on) {
    if (on && !this.micStream) {
      try {
        this.micStream = await this._open({ audio: { echoCancellation: true, noiseSuppression: true, autoGainControl: true } });
      } catch (err) { this._mediaError(err, 'microphone'); return; }
    }
    if (!on) { this.micStream?.getTracks().forEach((t) => t.stop()); this.micStream = null; }
    this.micOn = on;
    await this.audioTr?.sender.replaceTrack(on ? this.micStream.getAudioTracks()[0] : null).catch(() => {});
    this._applyMedia();
  }

  /** Opens (on) or closes (off) the webcam and puts it on the call (and the self view). */
  async setCam(on) {
    if (on && !this.camStream) {
      try { this.camStream = await this._open({ video: VIDEO }); } catch (err) { this._mediaError(err, 'webcam'); return; }
    }
    if (!on) { this.camStream?.getTracks().forEach((t) => t.stop()); this.camStream = null; }
    this.camOn = on;
    if (this.selfView) this.selfView.srcObject = on ? this.camStream : null;
    await this.videoTr?.sender.replaceTrack(on ? this.camStream.getVideoTracks()[0] : null).catch(() => {});
    this._applyMedia();
  }

  /** The truck's microphone on this computer's speakers. */
  setSpeaker(on) {
    this.speakerOn = on;
    this.audio.muted = !on;
    if (on) this.audio.play().catch(() => {});
    this.onState(this);
  }

  async _open(constraints) {
    if (!navigator.mediaDevices?.getUserMedia) throw new Error(window.isSecureContext ? 'no camera/microphone API in this browser' : 'needs https:// for the webcam and microphone');
    return navigator.mediaDevices.getUserMedia(constraints);
  }

  _mediaError(err, what) {
    this.message = err.name === 'NotAllowedError' ? `${what} permission denied` : err.name === 'NotFoundError' ? `no ${what} found` : err.message;
    this.onState(this);
  }

  /** Tells the truck screen what is off. */
  _applyMedia() {
    if (this.pc) this.send({ type: 'call_media', audio: this.micOn, video: this.camOn });
    this.onState(this);
  }

  /** Hangs up and closes the microphone and webcam (leaving live mode). */
  release() {
    this.hangUp('', false);
    this.micStream?.getTracks().forEach((t) => t.stop());
    this.camStream?.getTracks().forEach((t) => t.stop());
    this.micStream = null; this.camStream = null;
    this.micOn = false; this.camOn = false;
    if (this.selfView) this.selfView.srcObject = null;
    this.onState(this);
  }

  hangUp(reason = '', notify = true) {
    if (notify && this.pc) this.send({ type: 'call_end' });
    this.pc?.close();
    this.pc = null;
    this.audioTr = null;
    this.videoTr = null;
    // Keep what is unmuted open for the next (automatic) call
    this.audio.srcObject = null;
    if (this.upView) this.upView.srcObject = null;
    this.upStream = null;
    this.upOn = false;
    this.upPending = false;
    this.retryAt = Math.max(this.retryAt, performance.now() + 8000);
    this._set(reason && reason !== 'hung up' ? 'error' : 'idle', reason);
    if (this.state === 'error') setTimeout(() => { if (this.state === 'error') this._set('idle'); }, 6000);
  }
}
