import * as THREE from 'three';

/**
 * IndustrialSoundEngine
 *
 * Pure Web Audio API DSP Sound Engine for the Digital Twin Packaging Factory.
 * Synthesizes multi-channel industrial ambient beds, velocity-modulated servo drives,
 * conveyor/inverter hum, AGV traction & chimes, and edge-triggered pneumatic/mechanical foley
 * with 3D spatial attenuation and stereo panning relative to the active camera.
 */
export class IndustrialSoundEngine {
  constructor() {
    this.enabled = true;
    this.spatialEnabled = true;

    this.volumes = {
      master: 0.70,
      ambient: 0.45,
      conveyors: 0.65,
      robots: 0.75,
      alarms: 0.65
    };

    this.ctx = null;
    this.isReady = false;
    this.isUnlocked = false;

    // Master & Channel Gain Nodes
    this.masterGain = null;
    this.compressor = null;
    this.channels = {
      ambient: null,
      conveyors: null,
      robots: null,
      alarms: null
    };

    // Continuous Loop Nodes
    this._loops = {};
    this._noiseBuffer = null;

    // Pre-allocated math helpers for zero-GC spatial calculation
    this._camPos = new THREE.Vector3();
    this._camDir = new THREE.Vector3();
    this._camRight = new THREE.Vector3();
    this._worldUp = new THREE.Vector3(0, 1, 0);
    this._toSrc = new THREE.Vector3();

    // Fixed Station Positions
    this._posCabinet = new THREE.Vector3(0.55, 1.10, -2.28);
    this._posConveyorCenter = new THREE.Vector3(0.20, 0.85, -0.50);
    this._posDelta = new THREE.Vector3(1.20, 1.42, -0.10);
    this._posArm = new THREE.Vector3(-1.25, 0.90, -0.86);
    this._posPalletizer = new THREE.Vector3(-4.50, 1.20, -0.65);
    this._posSealer = new THREE.Vector3(-3.20, 0.95, -1.45);
    this._posPusher = new THREE.Vector3(2.45, 0.92, -0.32);
    this._posInkjet = new THREE.Vector3(-2.65, 0.95, -1.45);
    this._posStopper = new THREE.Vector3(-1.25, 0.85, -1.45);
    this._posSafetyDoor = new THREE.Vector3(-0.20, 1.10, 0.70);
    this._posHallCenter = new THREE.Vector3(-2.00, 3.00, 0.00);
    this._posFlowWrap = new THREE.Vector3(6.00, 1.10, -0.32);
    this._tmpAgvPos = new THREE.Vector3(-5.20, 0.25, -1.45);

    // State Transition Trackers (for passive edge-triggered foley)
    this._prev = {
      initialized: false,
      deltaPos: new THREE.Vector3(),
      armAngles: { s: 0, l: 0, u: 0, r: 0, b: 0, t: 0 },
      palAngles: { j1: 0, j2: 0, j3: 0, j4: 0, j5: 0, j6: 0 },
      deltaVac: false,
      armVac: false,
      palVac: false,
      palState: 'IDLE',
      pusherState: 'RETRACTED',
      stopperState: 'EXTENDED',
      clampState: 'CLAMPED',
      inkjetActive: false,
      cabinetPower: false,
      safetyGateClosed: true,
      agvLiftY: 0,
      agvChimeTimer: 0,
      alarmPhaseTimer: 0,
      alarmStep: 0
    };

    // Cached UI status listener
    this.onStateChange = null;
    this._attachUnlockListeners();
  }

  _attachUnlockListeners() {
    if (typeof window === 'undefined') return;
    const handleUnlock = () => {
      this.unlock();
      if (this.isUnlocked) {
        window.removeEventListener('pointerdown', handleUnlock);
        window.removeEventListener('keydown', handleUnlock);
      }
    };
    window.addEventListener('pointerdown', handleUnlock, { passive: true });
    window.addEventListener('keydown', handleUnlock, { passive: true });
  }

  unlock() {
    if (!this.ctx) {
      this._initContext();
    }
    if (!this.ctx) return false;
    if (this.ctx.state === 'suspended') {
      this.ctx.resume().then(() => {
        this.isUnlocked = (this.ctx.state === 'running');
        if (this.onStateChange) this.onStateChange();
      }).catch(() => {});
    } else if (this.ctx.state === 'running') {
      this.isUnlocked = true;
    }
    return this.isUnlocked;
  }

  _initContext() {
    try {
      const AudioCtx = window.AudioContext || window.webkitAudioContext;
      if (!AudioCtx) return;
      this.ctx = new AudioCtx();

      this.compressor = this.ctx.createDynamicsCompressor();
      this.compressor.threshold.setValueAtTime(-14, this.ctx.currentTime);
      this.compressor.knee.setValueAtTime(12, this.ctx.currentTime);
      this.compressor.ratio.setValueAtTime(4, this.ctx.currentTime);
      this.compressor.attack.setValueAtTime(0.004, this.ctx.currentTime);
      this.compressor.release.setValueAtTime(0.14, this.ctx.currentTime);

      this.masterGain = this.ctx.createGain();
      this.masterGain.gain.setValueAtTime(this.enabled ? this.volumes.master : 0, this.ctx.currentTime);
      this.masterGain.connect(this.compressor);
      this.compressor.connect(this.ctx.destination);

      for (const ch of ['ambient', 'conveyors', 'robots', 'alarms']) {
        const g = this.ctx.createGain();
        g.gain.setValueAtTime(this.volumes[ch], this.ctx.currentTime);
        g.connect(this.masterGain);
        this.channels[ch] = g;
      }

      this._createNoiseBuffer();
      this._buildContinuousLoops();
      this.isReady = true;
      this.isUnlocked = (this.ctx.state === 'running');
    } catch (err) {
      console.warn('[IndustrialSoundEngine] Web Audio initialization skipped:', err);
    }
  }

  _createNoiseBuffer() {
    const sampleRate = this.ctx.sampleRate;
    const length = sampleRate * 4; // 4-second seamless pink/brown noise loop
    const buffer = this.ctx.createBuffer(1, length, sampleRate);
    const data = buffer.getChannelData(0);
    let b0 = 0, b1 = 0, b2 = 0, b3 = 0, b4 = 0, b5 = 0, b6 = 0;
    for (let i = 0; i < length; i++) {
      const white = Math.random() * 2 - 1;
      b0 = 0.99886 * b0 + white * 0.0555179;
      b1 = 0.99332 * b1 + white * 0.0750759;
      b2 = 0.96900 * b2 + white * 0.1538520;
      b3 = 0.86650 * b3 + white * 0.3104856;
      b4 = 0.55000 * b4 + white * 0.5329522;
      b5 = -0.7616 * b5 - white * 0.0168980;
      const pink = (b0 + b1 + b2 + b3 + b4 + b5 + b6 + white * 0.5362) * 0.08;
      b6 = white * 0.115926;
      data[i] = Math.max(-1, Math.min(1, pink));
    }
    // Crossfade start/end for click-free loop
    const fadeSamples = Math.min(2048, Math.floor(length * 0.05));
    for (let i = 0; i < fadeSamples; i++) {
      const t = i / fadeSamples;
      const tail = length - fadeSamples + i;
      const blended = data[i] * t + data[tail] * (1 - t);
      data[i] = blended;
      data[tail] = blended;
    }
    this._noiseBuffer = buffer;
  }

  _makeStereoChannel(channelNode) {
    const gain = this.ctx.createGain();
    gain.gain.setValueAtTime(0, this.ctx.currentTime);
    let panner = null;
    if (this.ctx.createStereoPanner) {
      panner = this.ctx.createStereoPanner();
      panner.pan.setValueAtTime(0, this.ctx.currentTime);
      gain.connect(panner);
      panner.connect(channelNode);
    } else {
      gain.connect(channelNode);
    }
    return { gain, panner };
  }

  _makeNoiseSource() {
    const src = this.ctx.createBufferSource();
    src.buffer = this._noiseBuffer;
    src.loop = true;
    src.start();
    return src;
  }

  _buildContinuousLoops() {
    const now = this.ctx.currentTime;

    // 1. Factory Hall HVAC & Ventilation Air Bed
    {
      const out = this._makeStereoChannel(this.channels.ambient);
      const src = this._makeNoiseSource();
      const lp = this.ctx.createBiquadFilter();
      lp.type = 'lowpass';
      lp.frequency.setValueAtTime(270, now);
      const peak = this.ctx.createBiquadFilter();
      peak.type = 'peaking';
      peak.frequency.setValueAtTime(115, now);
      peak.Q.setValueAtTime(1.4, now);
      peak.gain.setValueAtTime(4.0, now);
      src.connect(lp);
      lp.connect(peak);
      peak.connect(out.gain);
      this._loops.hvac = out;
    }

    // 2. Electrical Cabinet 50Hz Transformer Hum & Cooling Fan
    {
      const out = this._makeStereoChannel(this.channels.ambient);
      const osc50 = this.ctx.createOscillator();
      osc50.type = 'sine';
      osc50.frequency.setValueAtTime(50, now);
      const g50 = this.ctx.createGain();
      g50.gain.setValueAtTime(0.45, now);

      const osc100 = this.ctx.createOscillator();
      osc100.type = 'triangle';
      osc100.frequency.setValueAtTime(100, now);
      const g100 = this.ctx.createGain();
      g100.gain.setValueAtTime(0.14, now);

      const fanSrc = this._makeNoiseSource();
      const fanBp = this.ctx.createBiquadFilter();
      fanBp.type = 'bandpass';
      fanBp.frequency.setValueAtTime(430, now);
      fanBp.Q.setValueAtTime(1.6, now);
      const gFan = this.ctx.createGain();
      gFan.gain.setValueAtTime(0.55, now);

      osc50.connect(g50); g50.connect(out.gain);
      osc100.connect(g100); g100.connect(out.gain);
      fanSrc.connect(fanBp); fanBp.connect(gFan); gFan.connect(out.gain);
      osc50.start();
      osc100.start();
      this._loops.cabinet = out;
    }

    // 3. Conveyor Belts & J1000 Inverter Drive
    {
      const out = this._makeStereoChannel(this.channels.conveyors);
      const rumbleSrc = this._makeNoiseSource();
      const rumbleBp = this.ctx.createBiquadFilter();
      rumbleBp.type = 'bandpass';
      rumbleBp.frequency.setValueAtTime(220, now);
      rumbleBp.Q.setValueAtTime(0.9, now);
      const rumbleGain = this.ctx.createGain();
      rumbleGain.gain.setValueAtTime(0.8, now);

      const invOsc = this.ctx.createOscillator();
      invOsc.type = 'sine';
      invOsc.frequency.setValueAtTime(1850, now);
      const invGain = this.ctx.createGain();
      invGain.gain.setValueAtTime(0.035, now);

      const motorOsc = this.ctx.createOscillator();
      motorOsc.type = 'triangle';
      motorOsc.frequency.setValueAtTime(110, now);
      const motorGain = this.ctx.createGain();
      motorGain.gain.setValueAtTime(0.14, now);

      rumbleSrc.connect(rumbleBp); rumbleBp.connect(rumbleGain); rumbleGain.connect(out.gain);
      invOsc.connect(invGain); invGain.connect(out.gain);
      motorOsc.connect(motorGain); motorGain.connect(out.gain);
      invOsc.start();
      motorOsc.start();
      this._loops.conveyor = { ...out, invOsc, motorOsc, rumbleBp };
    }

    // 4. Top Carton Sealer Side-Belt & Tape Roller
    {
      const out = this._makeStereoChannel(this.channels.conveyors);
      const src = this._makeNoiseSource();
      const bp = this.ctx.createBiquadFilter();
      bp.type = 'bandpass';
      bp.frequency.setValueAtTime(920, now);
      bp.Q.setValueAtTime(1.5, now);
      const osc = this.ctx.createOscillator();
      osc.type = 'sawtooth';
      osc.frequency.setValueAtTime(165, now);
      const lp = this.ctx.createBiquadFilter();
      lp.type = 'lowpass';
      lp.frequency.setValueAtTime(380, now);
      const og = this.ctx.createGain();
      og.gain.setValueAtTime(0.12, now);

      src.connect(bp); bp.connect(out.gain);
      osc.connect(lp); lp.connect(og); og.connect(out.gain);
      osc.start();
      this._loops.sealer = out;
    }

    // 4b. Upstream Flow-Wrap Machine & Cooling Tunnel Airflow
    {
      const out = this._makeStereoChannel(this.channels.conveyors);
      const fanSrc = this._makeNoiseSource();
      const fanBp = this.ctx.createBiquadFilter();
      fanBp.type = 'bandpass';
      fanBp.frequency.setValueAtTime(520, now);
      fanBp.Q.setValueAtTime(1.2, now);
      const fanGain = this.ctx.createGain();
      fanGain.gain.setValueAtTime(0.42, now);

      const jawOsc = this.ctx.createOscillator();
      jawOsc.type = 'triangle';
      jawOsc.frequency.setValueAtTime(138, now);
      const jawLp = this.ctx.createBiquadFilter();
      jawLp.type = 'lowpass';
      jawLp.frequency.setValueAtTime(340, now);
      const jawGain = this.ctx.createGain();
      jawGain.gain.setValueAtTime(0.14, now);

      fanSrc.connect(fanBp); fanBp.connect(fanGain); fanGain.connect(out.gain);
      jawOsc.connect(jawLp); jawLp.connect(jawGain); jawGain.connect(out.gain);
      jawOsc.start();
      this._loops.flowWrap = { ...out, jawOsc };
    }

    // 5. Delta 4-DOF High-Speed Servo Whirr
    {
      const out = this._makeStereoChannel(this.channels.robots);
      const osc = this.ctx.createOscillator();
      osc.type = 'sine';
      osc.frequency.setValueAtTime(1150, now);
      const gOsc = this.ctx.createGain();
      gOsc.gain.setValueAtTime(0.22, now);

      const src = this._makeNoiseSource();
      const bp = this.ctx.createBiquadFilter();
      bp.type = 'bandpass';
      bp.frequency.setValueAtTime(1450, now);
      bp.Q.setValueAtTime(3.2, now);
      const gNs = this.ctx.createGain();
      gNs.gain.setValueAtTime(0.35, now);

      osc.connect(gOsc); gOsc.connect(out.gain);
      src.connect(bp); bp.connect(gNs); gNs.connect(out.gain);
      osc.start();
      this._loops.delta = { ...out, osc, bp };
    }

    // 6. Yaskawa GP12 6-DOF Arm Servo + Gear Whine
    {
      const out = this._makeStereoChannel(this.channels.robots);
      const carrierOsc = this.ctx.createOscillator();
      carrierOsc.type = 'sine';
      carrierOsc.frequency.setValueAtTime(680, now);
      const gCar = this.ctx.createGain();
      gCar.gain.setValueAtTime(0.18, now);

      const gearOsc = this.ctx.createOscillator();
      gearOsc.type = 'triangle';
      gearOsc.frequency.setValueAtTime(220, now);
      const lp = this.ctx.createBiquadFilter();
      lp.type = 'lowpass';
      lp.frequency.setValueAtTime(520, now);
      const gGear = this.ctx.createGain();
      gGear.gain.setValueAtTime(0.22, now);

      carrierOsc.connect(gCar); gCar.connect(out.gain);
      gearOsc.connect(lp); lp.connect(gGear); gGear.connect(out.gain);
      carrierOsc.start();
      gearOsc.start();
      this._loops.arm = { ...out, carrierOsc, gearOsc };
    }

    // 7. KUKA KR210 Heavy Palletizer Servo Growl
    {
      const out = this._makeStereoChannel(this.channels.robots);
      const bassOsc = this.ctx.createOscillator();
      bassOsc.type = 'sawtooth';
      bassOsc.frequency.setValueAtTime(160, now);
      const lp = this.ctx.createBiquadFilter();
      lp.type = 'lowpass';
      lp.frequency.setValueAtTime(420, now);
      const gBass = this.ctx.createGain();
      gBass.gain.setValueAtTime(0.26, now);

      const servoOsc = this.ctx.createOscillator();
      servoOsc.type = 'sine';
      servoOsc.frequency.setValueAtTime(540, now);
      const gSrv = this.ctx.createGain();
      gSrv.gain.setValueAtTime(0.14, now);

      bassOsc.connect(lp); lp.connect(gBass); gBass.connect(out.gain);
      servoOsc.connect(gSrv); gSrv.connect(out.gain);
      bassOsc.start();
      servoOsc.start();
      this._loops.palletizer = { ...out, bassOsc, servoOsc };
    }

    // 8. AGV Electric Hub Drive & Hydraulic Scissor Lift
    {
      const out = this._makeStereoChannel(this.channels.robots);
      const driveOsc = this.ctx.createOscillator();
      driveOsc.type = 'triangle';
      driveOsc.frequency.setValueAtTime(260, now);
      const lp = this.ctx.createBiquadFilter();
      lp.type = 'lowpass';
      lp.frequency.setValueAtTime(620, now);
      const gDrive = this.ctx.createGain();
      gDrive.gain.setValueAtTime(0.24, now);

      const hydOsc = this.ctx.createOscillator();
      hydOsc.type = 'sawtooth';
      hydOsc.frequency.setValueAtTime(185, now);
      const hydLp = this.ctx.createBiquadFilter();
      hydLp.type = 'lowpass';
      hydLp.frequency.setValueAtTime(360, now);
      const gHyd = this.ctx.createGain();
      gHyd.gain.setValueAtTime(0, now);

      driveOsc.connect(lp); lp.connect(gDrive); gDrive.connect(out.gain);
      hydOsc.connect(hydLp); hydLp.connect(gHyd); gHyd.connect(out.gain);
      driveOsc.start();
      hydOsc.start();
      this._loops.agv = { ...out, driveOsc, gDrive, gHyd };
    }
  }

  setEnabled(enabled) {
    this.enabled = !!enabled;
    if (this.enabled) {
      this.unlock();
    }
    if (this.masterGain && this.ctx) {
      const target = this.enabled ? this.volumes.master : 0;
      this.masterGain.gain.setTargetAtTime(target, this.ctx.currentTime, 0.03);
    }
    if (this.onStateChange) this.onStateChange();
  }

  setSpatialEnabled(enabled) {
    this.spatialEnabled = !!enabled;
    if (this.onStateChange) this.onStateChange();
  }

  setChannelVolume(channel, value) {
    const v = Math.max(0, Math.min(1, Number(value) || 0));
    if (channel === 'master') {
      this.volumes.master = v;
      if (this.masterGain && this.ctx && this.enabled) {
        this.masterGain.gain.setTargetAtTime(v, this.ctx.currentTime, 0.03);
      }
    } else if (this.channels[channel]) {
      this.volumes[channel] = v;
      if (this.ctx) {
        this.channels[channel].gain.setTargetAtTime(v, this.ctx.currentTime, 0.03);
      }
    } else if (channel in this.volumes) {
      this.volumes[channel] = v;
    }
  }

  _updateCameraBasis(camera) {
    if (!camera) return false;
    camera.getWorldPosition(this._camPos);
    camera.getWorldDirection(this._camDir);
    this._camRight.crossVectors(this._camDir, this._worldUp);
    if (this._camRight.lengthSq() < 1e-5) {
      this._camRight.set(1, 0, 0);
    } else {
      this._camRight.normalize();
    }
    return true;
  }

  _computeSpatial(worldPos, refScale = 1.0) {
    if (!this.spatialEnabled || !worldPos) {
      return { att: 1.0, pan: 0.0 };
    }
    this._toSrc.subVectors(worldPos, this._camPos);
    const dist = this._toSrc.length();
    const effDist = Math.max(0, dist - 1.2) / Math.max(0.4, refScale);
    const att = Math.max(0.08, Math.min(1.0, 1.0 / (1.0 + 0.14 * Math.pow(effDist, 1.35))));
    let pan = 0.0;
    if (dist > 0.05) {
      this._toSrc.divideScalar(dist);
      pan = Math.max(-0.85, Math.min(0.85, this._camRight.dot(this._toSrc)));
    }
    return { att, pan };
  }

  _applyLoop(loop, targetGain, worldPos, refScale = 1.0, timeConst = 0.06) {
    if (!loop || !this.ctx) return;
    const now = this.ctx.currentTime;
    const { att, pan } = this._computeSpatial(worldPos, refScale);
    loop.gain.gain.setTargetAtTime(targetGain * att, now, timeConst);
    if (loop.panner) {
      loop.panner.pan.setTargetAtTime(pan, now, 0.08);
    }
  }

  _createOneShotRouter(channelName, worldPos, refScale = 1.2) {
    const ch = this.channels[channelName] || this.masterGain;
    const { att, pan } = this._computeSpatial(worldPos, refScale);
    const g = this.ctx.createGain();
    g.gain.setValueAtTime(att, this.ctx.currentTime);
    if (this.ctx.createStereoPanner) {
      const p = this.ctx.createStereoPanner();
      p.pan.setValueAtTime(pan, this.ctx.currentTime);
      g.connect(p);
      p.connect(ch);
    } else {
      g.connect(ch);
    }
    return g;
  }

  // =========================================================================
  // ONE-SHOT FOLEY SYNTHESIZERS
  // =========================================================================

  playVacuumEngage(worldPos = this._posDelta, heavy = false) {
    if (!this.enabled || !this.isReady || !this.isUnlocked) return;
    const now = this.ctx.currentTime;
    const dest = this._createOneShotRouter('robots', worldPos, 1.4);

    // Sharp solenoid micro-click
    const click = this.ctx.createOscillator();
    const cGain = this.ctx.createGain();
    click.type = 'triangle';
    click.frequency.setValueAtTime(heavy ? 620 : 940, now);
    click.frequency.exponentialRampToValueAtTime(180, now + 0.025);
    cGain.gain.setValueAtTime(0.16, now);
    cGain.gain.exponentialRampToValueAtTime(0.001, now + 0.03);
    click.connect(cGain); cGain.connect(dest);
    click.start(now); click.stop(now + 0.035);

    // Rising vacuum suction intake whoosh
    const ns = this.ctx.createBufferSource();
    ns.buffer = this._noiseBuffer;
    const bp = this.ctx.createBiquadFilter();
    bp.type = 'bandpass';
    bp.Q.setValueAtTime(2.6, now);
    bp.frequency.setValueAtTime(heavy ? 750 : 1200, now);
    bp.frequency.exponentialRampToValueAtTime(heavy ? 1800 : 2600, now + 0.11);
    const nGain = this.ctx.createGain();
    nGain.gain.setValueAtTime(0.001, now);
    nGain.gain.linearRampToValueAtTime(heavy ? 0.22 : 0.14, now + 0.025);
    nGain.gain.exponentialRampToValueAtTime(0.001, now + 0.13);
    ns.connect(bp); bp.connect(nGain); nGain.connect(dest);
    ns.start(now); ns.stop(now + 0.14);
  }

  playVacuumRelease(worldPos = this._posDelta, heavy = false) {
    if (!this.enabled || !this.isReady || !this.isUnlocked) return;
    const now = this.ctx.currentTime;
    const dest = this._createOneShotRouter('robots', worldPos, 1.4);

    // Compressed air blow-off puff ("pssst!")
    const ns = this.ctx.createBufferSource();
    ns.buffer = this._noiseBuffer;
    const bp = this.ctx.createBiquadFilter();
    bp.type = 'bandpass';
    bp.Q.setValueAtTime(1.4, now);
    bp.frequency.setValueAtTime(heavy ? 1900 : 2450, now);
    bp.frequency.exponentialRampToValueAtTime(900, now + 0.095);
    const nGain = this.ctx.createGain();
    nGain.gain.setValueAtTime(heavy ? 0.24 : 0.16, now);
    nGain.gain.exponentialRampToValueAtTime(0.001, now + 0.10);
    ns.connect(bp); bp.connect(nGain); nGain.connect(dest);
    ns.start(now); ns.stop(now + 0.11);
  }

  playPneumaticPusher(extending = true, worldPos = this._posPusher) {
    if (!this.enabled || !this.isReady || !this.isUnlocked) return;
    const now = this.ctx.currentTime;
    const dest = this._createOneShotRouter('robots', worldPos, 1.5);

    // Metallic cylinder stroke punch
    const thud = this.ctx.createOscillator();
    const tGain = this.ctx.createGain();
    thud.type = 'triangle';
    thud.frequency.setValueAtTime(extending ? 240 : 185, now);
    thud.frequency.exponentialRampToValueAtTime(58, now + 0.08);
    tGain.gain.setValueAtTime(extending ? 0.26 : 0.18, now);
    tGain.gain.exponentialRampToValueAtTime(0.001, now + 0.09);
    thud.connect(tGain); tGain.connect(dest);
    thud.start(now); thud.stop(now + 0.10);

    // High-pressure pneumatic exhaust hiss
    const ns = this.ctx.createBufferSource();
    ns.buffer = this._noiseBuffer;
    const hp = this.ctx.createBiquadFilter();
    hp.type = 'bandpass';
    hp.frequency.setValueAtTime(extending ? 2800 : 2100, now);
    hp.Q.setValueAtTime(1.2, now);
    const nGain = this.ctx.createGain();
    nGain.gain.setValueAtTime(extending ? 0.28 : 0.20, now);
    nGain.gain.exponentialRampToValueAtTime(0.001, now + (extending ? 0.15 : 0.12));
    ns.connect(hp); hp.connect(nGain); nGain.connect(dest);
    ns.start(now); ns.stop(now + 0.16);
  }

  playPneumaticValve(worldPos = this._posStopper) {
    if (!this.enabled || !this.isReady || !this.isUnlocked) return;
    const now = this.ctx.currentTime;
    const dest = this._createOneShotRouter('robots', worldPos, 1.4);

    const ns = this.ctx.createBufferSource();
    ns.buffer = this._noiseBuffer;
    const bp = this.ctx.createBiquadFilter();
    bp.type = 'bandpass';
    bp.frequency.setValueAtTime(2200, now);
    bp.Q.setValueAtTime(1.8, now);
    const g = this.ctx.createGain();
    g.gain.setValueAtTime(0.14, now);
    g.gain.exponentialRampToValueAtTime(0.001, now + 0.065);
    ns.connect(bp); bp.connect(g); g.connect(dest);
    ns.start(now); ns.stop(now + 0.07);
  }

  playInkjetPrint(worldPos = this._posInkjet) {
    if (!this.enabled || !this.isReady || !this.isUnlocked) return;
    const now = this.ctx.currentTime;
    const dest = this._createOneShotRouter('conveyors', worldPos, 1.4);

    const osc = this.ctx.createOscillator();
    osc.type = 'sine';
    osc.frequency.setValueAtTime(4200, now);
    osc.frequency.exponentialRampToValueAtTime(2600, now + 0.038);
    const g = this.ctx.createGain();
    g.gain.setValueAtTime(0.06, now);
    g.gain.exponentialRampToValueAtTime(0.001, now + 0.042);
    osc.connect(g); g.connect(dest);
    osc.start(now); osc.stop(now + 0.045);
  }

  playScannerBeep(isSuccess = true, worldPos = this._posInkjet) {
    if (!this.enabled) return;
    if (!this.isReady) this.unlock();
    if (!this.isReady || !this.isUnlocked) return;
    const now = this.ctx.currentTime;
    const dest = this._createOneShotRouter('alarms', worldPos, 1.6);

    if (isSuccess) {
      // Cognex/Honeywell crisp dual-chirp
      [2450, 2980].forEach((freq, i) => {
        const t0 = now + i * 0.05;
        const osc = this.ctx.createOscillator();
        const g = this.ctx.createGain();
        osc.type = 'sine';
        osc.frequency.setValueAtTime(freq, t0);
        g.gain.setValueAtTime(0.09, t0);
        g.gain.exponentialRampToValueAtTime(0.001, t0 + 0.045);
        osc.connect(g); g.connect(dest);
        osc.start(t0); osc.stop(t0 + 0.05);
      });
    } else {
      // Read error low double buzz
      [380, 320].forEach((freq, i) => {
        const t0 = now + i * 0.11;
        const osc = this.ctx.createOscillator();
        const g = this.ctx.createGain();
        osc.type = 'sawtooth';
        osc.frequency.setValueAtTime(freq, t0);
        g.gain.setValueAtTime(0.10, t0);
        g.gain.exponentialRampToValueAtTime(0.001, t0 + 0.09);
        osc.connect(g); g.connect(dest);
        osc.start(t0); osc.stop(t0 + 0.10);
      });
    }
  }

  playServoBrake(engaging = true, worldPos = this._posPalletizer) {
    if (!this.enabled || !this.isReady || !this.isUnlocked) return;
    const now = this.ctx.currentTime;
    const dest = this._createOneShotRouter('robots', worldPos, 1.8);

    const osc = this.ctx.createOscillator();
    osc.type = 'triangle';
    osc.frequency.setValueAtTime(engaging ? 130 : 175, now);
    osc.frequency.exponentialRampToValueAtTime(42, now + 0.09);
    const g = this.ctx.createGain();
    g.gain.setValueAtTime(0.20, now);
    g.gain.exponentialRampToValueAtTime(0.001, now + 0.10);
    osc.connect(g); g.connect(dest);
    osc.start(now); osc.stop(now + 0.11);
  }

  playBreakerSwitch(powerOn = true) {
    if (!this.enabled) return;
    if (!this.isReady) this.unlock();
    if (!this.isReady || !this.isUnlocked) return;
    const now = this.ctx.currentTime;
    const dest = this._createOneShotRouter('ambient', this._posCabinet, 1.8);

    // Heavy rotary isolator mechanical clunk
    const clunk = this.ctx.createOscillator();
    clunk.type = 'triangle';
    clunk.frequency.setValueAtTime(powerOn ? 185 : 140, now);
    clunk.frequency.exponentialRampToValueAtTime(38, now + 0.11);
    const cg = this.ctx.createGain();
    cg.gain.setValueAtTime(0.32, now);
    cg.gain.exponentialRampToValueAtTime(0.001, now + 0.12);
    clunk.connect(cg); cg.connect(dest);
    clunk.start(now); clunk.stop(now + 0.13);

    // 3-phase main contactor snap + boot chirp if ON
    if (powerOn) {
      const contactor = this.ctx.createOscillator();
      contactor.type = 'sawtooth';
      contactor.frequency.setValueAtTime(100, now + 0.06);
      const lp = this.ctx.createBiquadFilter();
      lp.type = 'lowpass';
      lp.frequency.setValueAtTime(420, now + 0.06);
      const kg = this.ctx.createGain();
      kg.gain.setValueAtTime(0.24, now + 0.06);
      kg.gain.exponentialRampToValueAtTime(0.001, now + 0.28);
      contactor.connect(lp); lp.connect(kg); kg.connect(dest);
      contactor.start(now + 0.06); contactor.stop(now + 0.30);

      const bootBeep = this.ctx.createOscillator();
      bootBeep.type = 'sine';
      bootBeep.frequency.setValueAtTime(1600, now + 0.16);
      const bg = this.ctx.createGain();
      bg.gain.setValueAtTime(0.06, now + 0.16);
      bg.gain.exponentialRampToValueAtTime(0.001, now + 0.25);
      bootBeep.connect(bg); bg.connect(dest);
      bootBeep.start(now + 0.16); bootBeep.stop(now + 0.26);
    }
  }

  playSafetyDoor(opening = true) {
    if (!this.enabled) return;
    if (!this.isReady) this.unlock();
    if (!this.isReady || !this.isUnlocked) return;
    const now = this.ctx.currentTime;
    const dest = this._createOneShotRouter('ambient', this._posSafetyDoor, 1.5);

    const latch = this.ctx.createOscillator();
    latch.type = 'square';
    latch.frequency.setValueAtTime(opening ? 480 : 320, now);
    latch.frequency.exponentialRampToValueAtTime(110, now + 0.065);
    const lp = this.ctx.createBiquadFilter();
    lp.type = 'lowpass';
    lp.frequency.setValueAtTime(900, now);
    const g = this.ctx.createGain();
    g.gain.setValueAtTime(0.14, now);
    g.gain.exponentialRampToValueAtTime(0.001, now + 0.075);
    latch.connect(lp); lp.connect(g); g.connect(dest);
    latch.start(now); latch.stop(now + 0.08);
  }

  _playAGVChime(worldPos) {
    if (!this.enabled || !this.isReady || !this.isUnlocked) return;
    const now = this.ctx.currentTime;
    const dest = this._createOneShotRouter('alarms', worldPos, 1.8);
    [1175, 880].forEach((freq, idx) => {
      const t0 = now + idx * 0.12;
      const osc = this.ctx.createOscillator();
      const g = this.ctx.createGain();
      osc.type = 'sine';
      osc.frequency.setValueAtTime(freq, t0);
      g.gain.setValueAtTime(0.001, t0);
      g.gain.linearRampToValueAtTime(0.075, t0 + 0.015);
      g.gain.exponentialRampToValueAtTime(0.001, t0 + 0.14);
      osc.connect(g); g.connect(dest);
      osc.start(t0); osc.stop(t0 + 0.15);
    });
  }

  playAGVWarningHorn(worldPos = this._tmpAgvPos) {
    if (!this.enabled) return;
    if (!this.isReady) this.unlock();
    if (!this.isReady || !this.isUnlocked) return;
    const now = this.ctx.currentTime;
    const dest = this._createOneShotRouter('alarms', worldPos, 2.0);
    [0, 0.18].forEach((offset) => {
      const t0 = now + offset;
      const osc = this.ctx.createOscillator();
      const g = this.ctx.createGain();
      osc.type = 'triangle';
      osc.frequency.setValueAtTime(580, t0);
      osc.frequency.exponentialRampToValueAtTime(740, t0 + 0.12);
      g.gain.setValueAtTime(0.08, t0);
      g.gain.exponentialRampToValueAtTime(0.001, t0 + 0.14);
      osc.connect(g); g.connect(dest);
      osc.start(t0); osc.stop(t0 + 0.15);
    });
  }

  _playPatliteAlarmTone(step) {
    if (!this.enabled || !this.isReady || !this.isUnlocked) return;
    const now = this.ctx.currentTime;
    const dest = this._createOneShotRouter('alarms', this._posSafetyDoor, 2.2);
    const osc = this.ctx.createOscillator();
    const g = this.ctx.createGain();
    osc.type = 'sawtooth';
    osc.frequency.setValueAtTime(step % 2 === 0 ? 980 : 740, now);
    const lp = this.ctx.createBiquadFilter();
    lp.type = 'lowpass';
    lp.frequency.setValueAtTime(2200, now);
    g.gain.setValueAtTime(0.001, now);
    g.gain.linearRampToValueAtTime(0.11, now + 0.02);
    g.gain.exponentialRampToValueAtTime(0.001, now + 0.24);
    osc.connect(lp); lp.connect(g); g.connect(dest);
    osc.start(now); osc.stop(now + 0.25);
  }

  // Test functions for SCADA Mixer UI
  testPneumatic() {
    this.unlock();
    this.playPneumaticPusher(true, this._camPos);
    setTimeout(() => this.playVacuumEngage(this._camPos, false), 190);
    setTimeout(() => this.playVacuumRelease(this._camPos, false), 370);
  }

  testAlarm() {
    this.unlock();
    this._playPatliteAlarmTone(0);
    setTimeout(() => this._playPatliteAlarmTone(1), 260);
    setTimeout(() => this.playScannerBeep(true, this._camPos), 560);
  }

  // =========================================================================
  // MAIN REAL-TIME AUDIO UPDATE LOOP
  // =========================================================================

  update(delta, state, camera) {
    if (!this.enabled || !this.isReady || !this.isUnlocked || !state) return;
    const dt = Math.max(0.004, Math.min(0.1, delta || 0.016));
    const {
      app,
      factory,
      deltaRobot,
      arm6DOF,
      heavyPalletizer,
      physicsEngine,
      agvController,
      hardwareBus
    } = state;

    this._updateCameraBasis(camera);
    const now = this.ctx.currentTime;

    // Initialize state snapshot on first active frame (avoids false foley bursts on unlock)
    if (!this._prev.initialized) {
      if (deltaRobot?.platformPos) this._prev.deltaPos.copy(deltaRobot.platformPos);
      if (arm6DOF?.angles) Object.assign(this._prev.armAngles, arm6DOF.angles);
      if (heavyPalletizer?.angles) Object.assign(this._prev.palAngles, heavyPalletizer.angles);
      this._prev.deltaVac = !!physicsEngine?.deltaVacuum?.active;
      this._prev.armVac = !!physicsEngine?.armVacuum?.active;
      this._prev.palVac = !!heavyPalletizer?.vacuumActive;
      this._prev.palState = heavyPalletizer?.state || 'IDLE';
      this._prev.pusherState = factory?.pusherState || 'RETRACTED';
      this._prev.stopperState = factory?.stopperState || 'EXTENDED';
      this._prev.clampState = factory?.clampState || 'CLAMPED';
      this._prev.inkjetActive = !!factory?.inkjetActiveDO;
      this._prev.cabinetPower = !!factory?.cabinetPowerOn;
      this._prev.safetyGateClosed = factory ? !!factory.safetyGateClosed : true;
      this._prev.agvLiftY = agvController?.currentLiftY || 0;
      this._prev.initialized = true;
    }

    // 1. Factory Hall Ambient Bed (HVAC + Cabinet 50Hz/Fan)
    this._applyLoop(this._loops.hvac, 0.14, this._posHallCenter, 6.0, 0.25);
    const cabOn = !!(factory?.cabinetPowerOn || app?.systemPower);
    this._applyLoop(this._loops.cabinet, cabOn ? 0.085 : 0.012, this._posCabinet, 1.4, 0.12);

    // 2. Conveyor Drive & J1000 Inverter
    let activeConvCount = 0;
    if (factory?.conveyor1Active) activeConvCount++;
    if (factory?.conveyor2Active) activeConvCount++;
    if (factory?.conveyor3Active) activeConvCount++;
    const rateMul = factory?.infeedRateMultiplier || 1.0;
    if (this._loops.conveyor) {
      const targetConvGain = activeConvCount > 0 ? (0.045 + activeConvCount * 0.025) * (0.85 + 0.15 * rateMul) : 0.0;
      this._loops.conveyor.invOsc.frequency.setTargetAtTime(1650 + 220 * rateMul, now, 0.1);
      this._loops.conveyor.motorOsc.frequency.setTargetAtTime(95 + 22 * rateMul, now, 0.1);
      this._applyLoop(this._loops.conveyor, targetConvGain, this._posConveyorCenter, 2.5, 0.08);
    }

    // 3. Top Carton Sealer & Upstream Flow-Wrapper
    const sealerGain = (factory?.sealerActive && activeConvCount > 0) ? 0.095 : 0.0;
    this._applyLoop(this._loops.sealer, sealerGain, this._posSealer, 1.5, 0.06);

    if (this._loops.flowWrap) {
      const flowGain = factory?.conveyor1Active ? (0.065 * (0.85 + 0.15 * rateMul)) : 0.0;
      this._loops.flowWrap.jawOsc.frequency.setTargetAtTime(115 + 32 * rateMul, now, 0.08);
      this._applyLoop(this._loops.flowWrap, flowGain, this._posFlowWrap, 2.0, 0.08);
    }

    // 4. Delta 4-DOF Servo Whirr
    if (deltaRobot?.platformPos && this._loops.delta) {
      const dist = deltaRobot.platformPos.distanceTo(this._prev.deltaPos);
      this._prev.deltaPos.copy(deltaRobot.platformPos);
      const vel = Math.min(2.5, dist / dt);
      const gain = vel > 0.03 ? Math.min(0.11, vel * 0.055) : 0.0;
      this._loops.delta.osc.frequency.setTargetAtTime(950 + vel * 480, now, 0.05);
      this._loops.delta.bp.frequency.setTargetAtTime(1200 + vel * 600, now, 0.05);
      this._applyLoop(this._loops.delta, gain, this._posDelta, 1.8, 0.05);
    }

    // 5. Yaskawa GP12 6-DOF Arm Servo
    if (arm6DOF?.angles && this._loops.arm) {
      let jointDelta = 0;
      for (const k of ['s', 'l', 'u', 'r', 'b', 't']) {
        jointDelta += Math.abs((arm6DOF.angles[k] || 0) - (this._prev.armAngles[k] || 0));
        this._prev.armAngles[k] = arm6DOF.angles[k] || 0;
      }
      const degPerSec = Math.min(360, jointDelta / dt);
      const gain = degPerSec > 2.0 ? Math.min(0.13, (degPerSec / 180) * 0.11) : 0.0;
      this._loops.arm.carrierOsc.frequency.setTargetAtTime(480 + degPerSec * 2.1, now, 0.06);
      this._loops.arm.gearOsc.frequency.setTargetAtTime(180 + degPerSec * 0.45, now, 0.06);
      this._applyLoop(this._loops.arm, gain, this._posArm, 1.8, 0.05);
    }

    // 6. KUKA KR210 Heavy Palletizer Servo Growl
    if (heavyPalletizer?.angles && this._loops.palletizer) {
      let palDelta = 0;
      for (const k of ['j1', 'j2', 'j3', 'j4', 'j5', 'j6']) {
        palDelta += Math.abs((heavyPalletizer.angles[k] || 0) - (this._prev.palAngles[k] || 0));
        this._prev.palAngles[k] = heavyPalletizer.angles[k] || 0;
      }
      const degPerSec = Math.min(260, palDelta / dt);
      const gain = degPerSec > 1.5 ? Math.min(0.15, (degPerSec / 130) * 0.13) : 0.0;
      this._loops.palletizer.bassOsc.frequency.setTargetAtTime(135 + degPerSec * 0.9, now, 0.07);
      this._loops.palletizer.servoOsc.frequency.setTargetAtTime(480 + degPerSec * 1.4, now, 0.07);
      this._applyLoop(this._loops.palletizer, gain, this._posPalletizer, 2.2, 0.06);
    }

    // 7. AGV Electric Drive, Scissor Lift Hydraulics & Safety Chime
    if (agvController && this._loops.agv) {
      if (factory?.agvGroup) {
        this._tmpAgvPos.copy(factory.agvGroup.position);
      }
      const isDriving = (agvController.state === 'TRANSITING' || agvController.state === 'RETURNING');
      const liftVel = Math.abs((agvController.currentLiftY || 0) - this._prev.agvLiftY) / dt;
      this._prev.agvLiftY = agvController.currentLiftY || 0;
      const isLifting = liftVel > 0.03;

      this._loops.agv.gDrive.gain.setTargetAtTime(isDriving ? 0.24 : 0.0, now, 0.06);
      this._loops.agv.gHyd.gain.setTargetAtTime(isLifting ? 0.22 : 0.0, now, 0.05);
      const totalAgvGain = (isDriving || isLifting) ? 0.13 : 0.0;
      this._applyLoop(this._loops.agv, totalAgvGain, this._tmpAgvPos, 2.0, 0.06);

      if (isDriving) {
        this._prev.agvChimeTimer += dt;
        if (this._prev.agvChimeTimer >= 1.15) {
          this._prev.agvChimeTimer = 0;
          this._playAGVChime(this._tmpAgvPos);
        }
      } else {
        this._prev.agvChimeTimer = 0.85;
      }
    }

    // =========================================================================
    // EDGE-TRIGGERED FOLEY EVENTS
    // =========================================================================

    // Delta Vacuum Suction
    const curDeltaVac = !!physicsEngine?.deltaVacuum?.active;
    if (curDeltaVac !== this._prev.deltaVac) {
      this._prev.deltaVac = curDeltaVac;
      if (curDeltaVac) this.playVacuumEngage(this._posDelta, false);
      else this.playVacuumRelease(this._posDelta, false);
    }

    // 6-DOF Arm Vacuum Suction
    const curArmVac = !!physicsEngine?.armVacuum?.active;
    if (curArmVac !== this._prev.armVac) {
      this._prev.armVac = curArmVac;
      if (curArmVac) this.playVacuumEngage(this._posArm, false);
      else this.playVacuumRelease(this._posArm, false);
    }

    // KUKA KR210 Heavy Vacuum & Brake Clunk
    const curPalVac = !!heavyPalletizer?.vacuumActive;
    if (curPalVac !== this._prev.palVac) {
      this._prev.palVac = curPalVac;
      if (curPalVac) this.playVacuumEngage(this._posPalletizer, true);
      else this.playVacuumRelease(this._posPalletizer, true);
    }
    const curPalState = heavyPalletizer?.state || 'IDLE';
    if (curPalState !== this._prev.palState) {
      if (this._prev.palState === 'IDLE' || curPalState === 'IDLE') {
        this.playServoBrake(curPalState === 'IDLE', this._posPalletizer);
      }
      this._prev.palState = curPalState;
    }

    // Pneumatic Reject Pusher
    const curPusher = factory?.pusherState || 'RETRACTED';
    if (curPusher !== this._prev.pusherState) {
      if (curPusher === 'EXTENDING') this.playPneumaticPusher(true, this._posPusher);
      else if (curPusher === 'RETRACTING') this.playPneumaticPusher(false, this._posPusher);
      this._prev.pusherState = curPusher;
    }

    // Stopper & Side Clamp Solenoid Valves
    const curStopper = factory?.stopperState || 'EXTENDED';
    if (curStopper !== this._prev.stopperState) {
      this._prev.stopperState = curStopper;
      this.playPneumaticValve(this._posStopper);
    }
    const curClamp = factory?.clampState || 'CLAMPED';
    if (curClamp !== this._prev.clampState) {
      this._prev.clampState = curClamp;
      this.playPneumaticValve(this._posStopper);
    }

    // Inkjet Printer Fire
    const curInkjet = !!factory?.inkjetActiveDO;
    if (curInkjet && !this._prev.inkjetActive) {
      this.playInkjetPrint(this._posInkjet);
    }
    this._prev.inkjetActive = curInkjet;

    // Main Cabinet 380V Breaker Isolator
    const curCabPower = !!factory?.cabinetPowerOn;
    if (curCabPower !== this._prev.cabinetPower) {
      this._prev.cabinetPower = curCabPower;
      this.playBreakerSwitch(curCabPower);
    }

    // Safety Interlock Door
    const curGateClosed = factory ? !!factory.safetyGateClosed : true;
    if (curGateClosed !== this._prev.safetyGateClosed) {
      this._prev.safetyGateClosed = curGateClosed;
      this.playSafetyDoor(!curGateClosed);
    }

    // Andon / E-Stop / Collision Alarm Buzzer
    const isAlarm = Boolean(
      factory?.andonState === 'ALARM' ||
      hardwareBus?.emergencyStop ||
      app?.isCollisionActive
    );
    if (isAlarm) {
      this._prev.alarmPhaseTimer += dt;
      if (this._prev.alarmPhaseTimer >= 0.55) {
        this._prev.alarmPhaseTimer = 0;
        this._playPatliteAlarmTone(this._prev.alarmStep++);
      }
    } else {
      this._prev.alarmPhaseTimer = 0.45;
      this._prev.alarmStep = 0;
    }
  }
}
