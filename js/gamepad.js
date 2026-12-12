// ============================================================
// gamepad.js — PlayStation controller (DualShock 4 / DualSense) teleop
// ============================================================
// The standard Gamepad API does not expose motion sensors, so the
// controller is read over WebHID instead (Chrome / Edge, secure context).
// The raw input report carries sticks, buttons and the 6-axis IMU.
//
// Mapping (IK mode is switched on when a clutch is first pressed):
//   Hold R1            = gyro clutch: turning the pad turns the tool
//   Hold L1            = move clutch: left stick moves in the horizontal
//                        plane, right stick up/down moves vertically
//   R2 (analogue)      = gripper: released = open, pulled = closed
//                        (only while teleoperation is enabled)
//   Triangle           = re-sync the IK target to the current end-effector
//   Circle             = E-Stop when the bridge is connected
//   Options            = re-zero the gyro (hold the pad still)
//
// Motion is relative and clutched, so the pad's own drift never moves the
// arm while the clutch is released. The target is leashed to the actual
// end-effector so it cannot run away when the arm hits a joint limit or the
// edge of the workspace.

import * as THREE from 'three';
import * as State from './state.js';
import { getEEWorldPosition, getEEWorldQuaternion } from './kinematics.js';
import { setIKMode, syncIKSliders } from './device.js';
import { sendBridgeCommand, setGripperOpening } from './websocket.js';
import { isMacroRunning } from './macro.js';

const SONY_VID = 0x054c;
const DS4_PIDS = [0x05c4, 0x09cc, 0x0ba0];
const DS5_PIDS = [0x0ce6, 0x0df2];

// Nominal gyro sensitivity for both pads (±2000 deg/s over int16). The
// per-unit calibration only moves this a few percent, and the rotation
// gain slider covers the rest.
const GYRO_LSB_PER_DPS = 16.4;
const GYRO_DEADBAND_DPS = 1.5;
const STICK_DEADZONE = 0.12;
const TRIGGER_DEADZONE = 0.05;

// How far the target may lead the real end-effector before it stops
const LEASH_POS_M = 0.03;
const LEASH_ANGLE_RAD = 20 * Math.PI / 180;

const BIAS_SAMPLES = 120;          // ~0.5 s at the BT report rate
const SLIDER_SYNC_MS = 200;

const SETTINGS_KEY = 'gamepadSettings';

// ── Live controller state ────────────────────────────────────
const pad = {
  device: null,
  kind: '',                 // 'DualShock 4' | 'DualSense'
  hasImu: false,
  lx: 0, ly: 0, rx: 0, ry: 0,
  l2: 0, r2: 0,
  buttons: {},              // name -> bool
  gyro: new THREE.Vector3(),        // deg/s, bias removed, pad frame
  gyroRaw: new THREE.Vector3(),     // deg/s, before bias removal
  bias: new THREE.Vector3(),
  biasAcc: new THREE.Vector3(),
  biasCount: -1,                    // >= 0 while calibrating
  biasMin: new THREE.Vector3(),
  biasMax: new THREE.Vector3(),
  gyroDead: false,                  // IMU fields present but never change
  lastReport: 0,
};

const settings = {
  rotGain: 1.0,             // multiplies the pad's angular rate
  speedMm: 80,              // translation speed at full stick, mm/s
  frame: 'view',            // 'view' | 'tool'
  invert: { x: false, y: false, z: false },
};

let _prevButtons = {};
let _lastSliderSync = 0;
let _r2Touched = false;
let _lastTime = 0;
let _ui = null;

// Scratch
const _omega = new THREE.Vector3();
const _axis = new THREE.Vector3();
const _dq = new THREE.Quaternion();
const _yawQ = new THREE.Quaternion();
const _camFwd = new THREE.Vector3();
const _move = new THREE.Vector3();
const _ee = new THREE.Vector3();
const _eeQ = new THREE.Quaternion();
const _newQ = new THREE.Quaternion();
const _UP = new THREE.Vector3(0, 1, 0);

// ============================================================
// Report parsing
// ============================================================

const s16 = (dv, o) => dv.getInt16(o, true);
const stick = (b) => {
  const v = (b - 128) / 127;
  return Math.abs(v) < STICK_DEADZONE ? 0 : Math.max(-1, Math.min(1, v));
};

// Both pads share the same bit layout across three button bytes
function decodeButtons(b0, b1, b2) {
  const dpad = b0 & 0x0f;   // 0 = N, clockwise, 8 = released
  return {
    up:    dpad === 7 || dpad === 0 || dpad === 1,
    right: dpad >= 1 && dpad <= 3,
    down:  dpad >= 3 && dpad <= 5,
    left:  dpad >= 5 && dpad <= 7,
    square:   !!(b0 & 0x10), cross:  !!(b0 & 0x20),
    circle:   !!(b0 & 0x40), triangle: !!(b0 & 0x80),
    l1: !!(b1 & 0x01), r1: !!(b1 & 0x02),
    l2b: !!(b1 & 0x04), r2b: !!(b1 & 0x08),
    share: !!(b1 & 0x10), options: !!(b1 & 0x20),
    l3: !!(b1 & 0x40), r3: !!(b1 & 0x80),
    ps: !!(b2 & 0x01), touchpad: !!(b2 & 0x02),
  };
}

function onInputReport(e) {
  const dv = e.data;
  const id = e.reportId;
  const isDS5 = pad.kind === 'DualSense';
  let o = 0, layout;

  if (isDS5) {
    if (id === 0x31) { o = 1; layout = 'ds5'; }
    else if (id === 0x01 && dv.byteLength >= 63) { layout = 'ds5'; }
    else if (id === 0x01) { layout = 'basic'; }
    else return;
  } else {
    if (id === 0x11) { o = 2; layout = 'ds4'; }
    else if (id === 0x01 && dv.byteLength >= 63) { layout = 'ds4'; }
    else if (id === 0x01) { layout = 'basic'; }
    else return;
  }

  pad.lx = stick(dv.getUint8(o + 0));
  pad.ly = stick(dv.getUint8(o + 1));
  pad.rx = stick(dv.getUint8(o + 2));
  pad.ry = stick(dv.getUint8(o + 3));

  let g = -1;
  if (layout === 'ds5') {
    pad.l2 = dv.getUint8(o + 4) / 255;
    pad.r2 = dv.getUint8(o + 5) / 255;
    pad.buttons = decodeButtons(dv.getUint8(o + 7), dv.getUint8(o + 8), dv.getUint8(o + 9));
    g = o + 15;
  } else {
    // DS4 full report, and the reduced BT report of either pad
    pad.buttons = decodeButtons(dv.getUint8(o + 4), dv.getUint8(o + 5), dv.getUint8(o + 6));
    pad.l2 = dv.getUint8(o + 7) / 255;
    pad.r2 = dv.getUint8(o + 8) / 255;
    if (layout === 'ds4') g = o + 12;
  }

  pad.hasImu = g >= 0;
  if (pad.hasImu) {
    // Pad frame: +X right, +Y up, +Z toward the player. Rates follow the
    // right-hand rule about those axes.
    pad.gyroRaw.set(
      s16(dv, g) / GYRO_LSB_PER_DPS,
      s16(dv, g + 2) / GYRO_LSB_PER_DPS,
      s16(dv, g + 4) / GYRO_LSB_PER_DPS,
    );
    if (pad.biasCount >= 0) {
      pad.biasAcc.add(pad.gyroRaw);
      if (pad.biasCount === 0) { pad.biasMin.copy(pad.gyroRaw); pad.biasMax.copy(pad.gyroRaw); }
      pad.biasMin.min(pad.gyroRaw);
      pad.biasMax.max(pad.gyroRaw);
      if (++pad.biasCount >= BIAS_SAMPLES) {
        pad.bias.copy(pad.biasAcc).divideScalar(pad.biasCount);
        pad.biasCount = -1;
        // A real gyro always shows some sensor noise, even at rest. Fields
        // that hold one value exactly mean the pad does not fill them in,
        // as with many third-party DS4-compatible controllers.
        pad.gyroDead = pad.biasMin.equals(pad.biasMax);
        if (pad.gyroDead) {
          setStatus(`${pad.kind} connected, but it sends no gyro data (sensor fields stay constant). Sticks still work with L1; R1 gyro control is unavailable on this controller`, 'error');
        } else {
          setStatus(`${pad.kind} connected, gyro zeroed`);
        }
      }
    }
    pad.gyro.copy(pad.gyroRaw).sub(pad.bias);
    for (const k of ['x', 'y', 'z']) {
      if (Math.abs(pad.gyro[k]) < GYRO_DEADBAND_DPS) pad.gyro[k] = 0;
      if (settings.invert[k]) pad.gyro[k] = -pad.gyro[k];
    }
  } else {
    pad.gyro.set(0, 0, 0);
  }
  pad.lastReport = performance.now();
}

// ============================================================
// Connection
// ============================================================

function kindOf(device) {
  if (device.vendorId !== SONY_VID) return '';
  if (DS5_PIDS.includes(device.productId)) return 'DualSense';
  if (DS4_PIDS.includes(device.productId)) return 'DualShock 4';
  return '';
}

async function openDevice(device) {
  const kind = kindOf(device);
  if (!kind) return false;
  if (pad.device === device && device.opened) return true;
  try {
    if (!device.opened) await device.open();
  } catch (err) {
    console.warn('[gamepad] open failed', err);
    setStatus(`Cannot open ${kind}: ${err.message}. On Linux, install udev/70-playstation-controller.rules`, 'error');
    return false;
  }
  pad.device = device;
  pad.kind = kind;
  device.addEventListener('inputreport', onInputReport);

  // Over Bluetooth both pads send a reduced report without the IMU until
  // the calibration feature report has been read. Over USB this is a no-op.
  for (const rid of [0x05, 0x02]) {
    try { await device.receiveFeatureReport(rid); break; } catch { /* next */ }
  }

  setStatus(`${kind} connected, zeroing gyro: hold it still`);
  zeroGyro();
  updateUI();
  return true;
}

async function requestPad() {
  if (!('hid' in navigator)) {
    setStatus('WebHID is not available. Use Chrome or Edge over https:// or localhost', 'error');
    return;
  }
  try {
    const devices = await navigator.hid.requestDevice({
      filters: [...DS4_PIDS, ...DS5_PIDS].map(productId => ({ vendorId: SONY_VID, productId })),
    });
    for (const d of devices) if (await openDevice(d)) return;
    if (!devices.length) setStatus('No controller chosen');
  } catch (err) {
    setStatus(`Connect failed: ${err.message}`, 'error');
  }
}

async function disconnectPad() {
  const d = pad.device;
  pad.device = null;
  pad.hasImu = false;
  releaseControls();
  if (d) {
    d.removeEventListener('inputreport', onInputReport);
    try { await d.close(); } catch { /* already gone */ }
  }
  setStatus('Disconnected');
  updateUI();
}

function zeroGyro() {
  pad.biasAcc.set(0, 0, 0);
  pad.biasCount = 0;
}

function releaseControls() {
  pad.buttons = {};
  pad.lx = pad.ly = pad.rx = pad.ry = pad.l2 = pad.r2 = 0;
  pad.gyro.set(0, 0, 0);
}

// ============================================================
// Per-frame update (called from the animate loop)
// ============================================================

const edge = (name) => !!pad.buttons[name] && !_prevButtons[name];

export function updateGamepad() {
  const now = performance.now();
  const dt = _lastTime ? Math.min((now - _lastTime) / 1000, 0.1) : 0;
  _lastTime = now;
  if (!pad.device) return;

  // A pad that has gone quiet (out of range, asleep) must not keep
  // driving with its last reading.
  if (now - pad.lastReport > 250) releaseControls();

  const b = pad.buttons;
  const dev = State.activeDevice;

  if (edge('circle') && State.bridgeActive) sendBridgeCommand('estop');
  if (edge('options')) {
    setStatus(`${pad.kind}: zeroing gyro, hold it still`);
    zeroGyro();
  }

  const canDrive = dev && dev.type !== 'hexapod' && !dev.isBranching && dev.ikTarget;
  const gyroOn = canDrive && b.r1 && pad.hasImu && !pad.gyroDead && pad.biasCount < 0;
  const moveOn = canDrive && b.l1;

  if (canDrive && (edge('r1') || edge('l1') || edge('triangle'))) {
    if (!dev.ikMode) setIKMode(dev, true);    // also syncs target to the EE
    else syncTargetToEE(dev);
  }

  if (canDrive && dev.ikMode && !isMacroRunning() && dt > 0 && (gyroOn || moveOn)) {
    State.scene.updateMatrixWorld();
    _ee.copy(getEEWorldPosition(dev));
    _eeQ.copy(getEEWorldQuaternion(dev));

    // Frame whose axes the pad's axes are mapped onto. 'view' uses only the
    // camera's heading, so a pad held level drives about world vertical.
    const cam = State.activeCamera;
    cam.getWorldDirection(_camFwd);
    _yawQ.setFromAxisAngle(_UP, Math.atan2(-_camFwd.x, -_camFwd.z));

    let changed = false;

    if (gyroOn) {
      _omega.copy(pad.gyro).multiplyScalar(THREE.MathUtils.DEG2RAD * settings.rotGain);
      const angle = _omega.length() * dt;
      if (angle > 0) {
        _axis.copy(_omega).normalize();
        if (settings.frame === 'tool') {
          _dq.setFromAxisAngle(_axis, angle);
          _newQ.copy(dev.ikTargetQuat).multiply(_dq);
        } else {
          _axis.applyQuaternion(_yawQ);
          _dq.setFromAxisAngle(_axis, angle);
          _newQ.copy(_dq).multiply(dev.ikTargetQuat);
        }
        // Leash: accept the step unless it takes the target further from
        // where the tool actually is than the allowed lead.
        const before = dev.ikTargetQuat.angleTo(_eeQ);
        const after = _newQ.angleTo(_eeQ);
        if (after < LEASH_ANGLE_RAD || after < before) {
          dev.ikTargetQuat.copy(_newQ).normalize();
          changed = true;
        }
      }
    }

    if (moveOn) {
      // Stick up is negative. Left stick: strafe / push away from the
      // viewer, right stick vertical: up / down.
      _move.set(pad.lx, -pad.ry, pad.ly).applyQuaternion(_yawQ);
      if (_move.lengthSq() > 0) {
        _move.multiplyScalar(settings.speedMm / 1000 * dt);
        const p = dev.ikTarget.position;
        const before = p.distanceTo(_ee);
        _move.add(p);
        const after = _move.distanceTo(_ee);
        if (after < LEASH_POS_M || after < before) {
          p.copy(_move);
          changed = true;
        }
      }
    }

    if (changed) {
      dev.ikTarget.quaternion.copy(dev.ikTargetQuat);
      dev.ikTargetEuler.setFromQuaternion(dev.ikTargetQuat, 'YZX');
      State.requestRender();
      if (now - _lastSliderSync > SLIDER_SYNC_MS) {
        _lastSliderSync = now;
        syncIKSliders(dev);
      }
    }
  }

  // Gripper on R2, same arming rule as the VR trigger. Nothing is sent until
  // R2 has been pulled once, so connecting a pad never overrides the panel.
  const g = State.gripperState;
  if (State.bridgeEnabled && g && g.present) {
    let v = pad.r2;
    if (v >= TRIGGER_DEADZONE) _r2Touched = true;
    if (_r2Touched) setGripperOpening(1 - (v < TRIGGER_DEADZONE ? 0 : v));
  } else {
    _r2Touched = false;
  }

  _prevButtons = { ...b };
  updateLiveUI(gyroOn, moveOn);
}

function syncTargetToEE(dev) {
  State.scene.updateMatrixWorld(true);
  dev.ikTarget.position.copy(getEEWorldPosition(dev));
  dev.ikTargetQuat.copy(getEEWorldQuaternion(dev));
  dev.ikTargetEuler.setFromQuaternion(dev.ikTargetQuat, 'YZX');
  dev.ikTarget.quaternion.copy(dev.ikTargetQuat);
  syncIKSliders(dev);
  State.requestRender();
}

// ============================================================
// UI
// ============================================================

function setStatus(msg, cls = '') {
  if (!_ui) return;
  _ui.status.textContent = msg;
  _ui.status.style.color = cls === 'error' ? '#f88' : '#889';
}

function updateUI() {
  if (!_ui) return;
  _ui.connectBtn.textContent = pad.device ? 'Disconnect' : 'Connect Controller';
  _ui.connectBtn.classList.toggle('active', !!pad.device);
  _ui.zeroBtn.disabled = !pad.device;
}

let _lastLive = 0;
function updateLiveUI(gyroOn, moveOn) {
  const now = performance.now();
  if (!_ui || now - _lastLive < 100) return;
  _lastLive = now;
  const g = pad.gyro;
  _ui.live.textContent = pad.gyroDead ? 'no gyro data from this pad'
    : pad.hasImu
    ? `gyro ${g.x.toFixed(0).padStart(4)} ${g.y.toFixed(0).padStart(4)} ${g.z.toFixed(0).padStart(4)} °/s`
    : 'no motion data yet';
  _ui.mode.textContent = gyroOn && moveOn ? 'ROTATE + MOVE' : gyroOn ? 'ROTATE' : moveOn ? 'MOVE' : 'idle';
  _ui.mode.style.color = gyroOn || moveOn ? '#6f6' : '#667';
}

function loadSettings() {
  try {
    const s = JSON.parse(localStorage.getItem(SETTINGS_KEY));
    if (s) Object.assign(settings, s, { invert: { ...settings.invert, ...s.invert } });
  } catch { /* defaults */ }
}
const saveSettings = () => localStorage.setItem(SETTINGS_KEY, JSON.stringify(settings));

export function initGamepad() {
  const el = (id) => document.getElementById(id);
  if (!el('gamepadConnectBtn')) return;
  loadSettings();

  _ui = {
    connectBtn: el('gamepadConnectBtn'),
    zeroBtn: el('gamepadZeroBtn'),
    status: el('gamepad-status'),
    live: el('gamepad-live'),
    mode: el('gamepad-mode'),
  };

  _ui.connectBtn.addEventListener('click', () => (pad.device ? disconnectPad() : requestPad()));
  _ui.zeroBtn.addEventListener('click', () => {
    setStatus(`${pad.kind}: zeroing gyro, hold it still`);
    zeroGyro();
  });

  const rot = el('gamepadRotGain'), rotVal = el('gamepadRotGainVal');
  rot.value = Math.round(settings.rotGain * 100);
  rotVal.textContent = `${rot.value}%`;
  rot.addEventListener('input', () => {
    settings.rotGain = rot.value / 100;
    rotVal.textContent = `${rot.value}%`;
    saveSettings();
  });

  const spd = el('gamepadSpeed'), spdVal = el('gamepadSpeedVal');
  spd.value = settings.speedMm;
  spdVal.textContent = `${spd.value} mm/s`;
  spd.addEventListener('input', () => {
    settings.speedMm = +spd.value;
    spdVal.textContent = `${spd.value} mm/s`;
    saveSettings();
  });

  const frameBtn = el('gamepadFrameBtn');
  const showFrame = () => { frameBtn.textContent = `Frame: ${settings.frame === 'tool' ? 'Tool' : 'View'}`; };
  showFrame();
  frameBtn.addEventListener('click', () => {
    settings.frame = settings.frame === 'tool' ? 'view' : 'tool';
    showFrame();
    saveSettings();
  });

  for (const k of ['x', 'y', 'z']) {
    const cb = el(`gamepadInv${k.toUpperCase()}`);
    cb.checked = settings.invert[k];
    cb.addEventListener('change', () => { settings.invert[k] = cb.checked; saveSettings(); });
  }

  updateUI();

  if (!('hid' in navigator)) {
    setStatus('WebHID not available here (needs Chrome/Edge over https:// or localhost)');
    _ui.connectBtn.disabled = true;
    return;
  }

  // Reopen a controller the user has already granted, and follow it
  // across power cycles and Bluetooth reconnects.
  navigator.hid.getDevices().then(async (devs) => {
    for (const d of devs) if (await openDevice(d)) break;
  });
  navigator.hid.addEventListener('connect', (e) => { if (!pad.device) openDevice(e.device); });
  navigator.hid.addEventListener('disconnect', (e) => {
    if (e.device === pad.device) {
      pad.device = null;
      pad.hasImu = false;
      releaseControls();
      setStatus('Controller disconnected');
      updateUI();
    }
  });
}
