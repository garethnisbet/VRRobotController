// ============================================================
// js/websocket.js — WebSocket API
// ============================================================
import * as THREE from 'three';
import * as State from './state.js';
import {
  updateFK, getEEWorldPosition, getEEWorldQuaternion, clampJoints,
  kappaToEuler, eulerToKappa, getCompensation, updateVirtualAngles,
  updateChain, pyEulerFromRelQuat, relQuatFromPyEuler,
} from './kinematics.js';
import { loadDevice } from './device.js';
import { updateSliders, setIKMode, syncIKSliders, setDeviceOpacity } from './device.js';
import { updateHexapodPose, computeLegLengthsFromPose, solveHexapodFK } from './hexapod.js';
import {
  rebuildDeviceList, rebuildParentDropdown, removeDevice,
  setDeviceParent, rebuildDeviceParentDropdown, buildControlPanel,
  rebuildPrimaryModelDropdown, syncDeviceOpacitySlider,
} from './panel.js';
import {
  setSTLParent, addPrimitive, duplicateSTL, deselectSTL,
  exportSceneState, syncSTLVisibility, addObjectFromBuffer,
} from './stl.js';
import {
  clearCollisionHighlights, setCollisionHeadless, isCollisionHeadless, updateCollisionLoop,
} from './collision.js';
import { setOrtho } from './scene.js';

const deg2rad = Math.PI / 180;
const rad2deg = 180 / Math.PI;

// ============================================================
// Session ID — persists within the browser session so reconnects
// reuse the same ID and the server can route to this specific tab.
// ============================================================
function getSessionId() {
  let id = sessionStorage.getItem('sessionId');
  if (!id) {
    id = Math.random().toString(16).slice(2, 10);
    sessionStorage.setItem('sessionId', id);
  }
  return id;
}

export function getWsSessionId() { return getSessionId(); }

// ============================================================
// Info panel — shown when the status bar is clicked
// ============================================================
export function initWsInfoPanel() {
  if (location.protocol === 'file:') return;

  const statusEl = document.getElementById('ws-status');
  const panel    = document.getElementById('ws-info-panel');
  if (!statusEl || !panel) return;

  const sid    = getSessionId();
  const proto  = 'wss:';
  const wsUrl  = `${proto}//${location.hostname}:443/ws?session=${sid}`;
  const cmd    = `python3 robot_ipython.py --session ${sid} --url ${wsUrl}`;

  document.getElementById('wsi-session').textContent = sid;
  document.getElementById('wsi-cmd').textContent     = cmd;

  // Toggle panel on status-bar click
  statusEl.addEventListener('click', () => {
    panel.hidden = !panel.hidden;
  });

  // Dismiss on outside click
  document.addEventListener('click', (e) => {
    if (!panel.hidden && !panel.contains(e.target) && !statusEl.contains(e.target)) {
      panel.hidden = true;
    }
  });

  // Copy buttons
  panel.addEventListener('click', (e) => {
    const btn = e.target.closest('.wsi-copy');
    if (!btn) return;
    const srcId = btn.dataset.copy;
    const text  = document.getElementById(srcId)?.textContent || '';
    navigator.clipboard.writeText(text).then(() => {
      btn.classList.add('copied');
      btn.textContent = '✓';
      setTimeout(() => { btn.classList.remove('copied'); btn.textContent = '⎘'; }, 1500);
    });
  });
}

// ============================================================
// Status indicator
// ============================================================
export function wsSetStatus(state) {
  const wsDot  = document.getElementById('ws-dot');
  const wsText = document.getElementById('ws-text');
  wsDot.className = 'dot ' + (state === 'on' ? 'on' : state === 'err' ? 'err' : 'off');
  const sid = getSessionId();
  wsText.textContent = state === 'on'  ? `API: connected [${sid}]` :
                        state === 'err' ? 'API: error' : 'API: not connected';
}

// ============================================================
// buildState
// ============================================================
export function buildState(dev) {
  dev = dev || State.activeDevice;
  if (!dev) return { type: 'state' };
  State.scene.updateMatrixWorld(true);

  if (dev.type === 'hexapod') {
    const p = dev.platformGroup.position;
    const lengths = computeLegLengthsFromPose(dev, dev.platformPose).map(l => +(l * 1000).toFixed(4));
    return {
      type: 'state',
      device: dev.name,
      deviceType: 'hexapod',
      platformPose: [...dev.platformPose],
      legLengths: lengths,
      platformPosition: [+(p.x * 1000).toFixed(4), +(p.z * 1000).toFixed(4), +(p.y * 1000).toFixed(4)],
      collisionEnabled: State.collisionEnabled,
      collision: State.collisionEnabled && State.lastCollisions.length > 0,
      collisions: State.collisionEnabled ? State.lastCollisions.map(c => ({ link: c.linkName, object: c.stlName })) : [],
    };
  }

  const eePos  = getEEWorldPosition(dev);
  const eeQuat = getEEWorldQuaternion(dev);
  const relQuat = eeQuat.clone().multiply(dev.homeQuaternionInv);
  const [_a, _b, _g] = pyEulerFromRelQuat(relQuat);
  return {
    type: 'state',
    device: dev.name,
    deviceType: dev.type || 'serial',
    joints: dev.sliderJointMap.map(ji => +(dev.apiSign[ji] * dev.jointAngles[ji] * rad2deg).toFixed(4)),
    jointNames: dev.sliderJointMap.map(ji => dev.config.joints[ji].name),
    eePosition:    [+(eePos.x * 1000).toFixed(4), +(eePos.z * 1000).toFixed(4), +(eePos.y * 1000).toFixed(4)],
    eeOrientation: [+_a.toFixed(4), +_b.toFixed(4), +_g.toFixed(4)],
    mode: dev.ikMode ? 'IK' : 'FK',
    ikError: dev.ikMode ? +((getEEWorldPosition(dev).distanceTo(dev.ikTarget.position)) * 1000).toFixed(3) : null,
    collisionEnabled: State.collisionEnabled,
    collision: State.collisionEnabled && State.lastCollisions.length > 0,
    collisions: State.collisionEnabled ? State.lastCollisions.map(c => ({ link: c.linkName, object: c.stlName })) : [],
    ...(dev.isKappaGeometry ? { chi: +-((dev.kappaSignPositive ? 1 : -1) * kappaToEuler(dev, dev.jointAngles[dev.kappaJointIdx] * rad2deg).chi).toFixed(2) } : {}),
    // Latest real-robot bridge status (null unless one reported in the last 2 s), so
    // API clients can tell a real arm is attached and wait for it to arrive.
    bridge: _lastBridge && performance.now() - _lastBridgeT < 2000 ? _lastBridge : null,
  };
}

// ============================================================
// wsSend
// ============================================================
// Replies normally go out over the socket. A caller that drives handleCommand
// directly (the macro runner) can install a sink to see them too; install it
// around the synchronous handleCommand call and remove it straight after, as
// every reply passes through here while it is set.
let _replySink = null;
export function setReplySink(fn) { _replySink = fn; }

export function wsSend(data) {
  if (_replySink) {
    try { _replySink(data); } catch (e) { console.warn('[WS] reply sink threw:', e); }
  }
  if (State.ws && State.ws.readyState === WebSocket.OPEN) {
    State.ws.send(JSON.stringify(data));
  }
}

// ============================================================
// resolveTargetDevice
// ============================================================
export function resolveTargetDevice(data) {
  if (data.device) {
    return State.devices.find(d => d.name === data.device || d.id === data.device) || null;
  }
  return State.activeDevice;
}

// ============================================================
// buildObjectInfo
// ============================================================
const _buildInfoBB = new THREE.Box3();

// fastWorldAABB helper (local copy to avoid circular import with collision.js)
const _bbCorners = new Array(8).fill(null).map(() => new THREE.Vector3());
function _fastWorldAABB(mesh, target) {
  if (!mesh.geometry.boundingBox) mesh.geometry.computeBoundingBox();
  const bb = mesh.geometry.boundingBox;
  const m = mesh.matrixWorld;
  let i = 0;
  for (let x = 0; x <= 1; x++)
    for (let y = 0; y <= 1; y++)
      for (let z = 0; z <= 1; z++)
        _bbCorners[i++].set(
          x ? bb.max.x : bb.min.x,
          y ? bb.max.y : bb.min.y,
          z ? bb.max.z : bb.min.z
        ).applyMatrix4(m);
  target.makeEmpty();
  for (let j = 0; j < 8; j++) target.expandByPoint(_bbCorners[j]);
  return target;
}

const _objWorldPos = new THREE.Vector3();
const _objWorldQuat = new THREE.Quaternion();

export function buildObjectInfo(entry, index) {
  const m = entry.mesh;
  const p = m.position;
  const r = m.rotation;
  const s = m.scale;

  let worldBB = null;
  if (!entry.isPointCloud && m.geometry) {
    m.updateMatrixWorld(false);
    _fastWorldAABB(m, _buildInfoBB);
    worldBB = {
      min: [+_buildInfoBB.min.x.toFixed(4), +_buildInfoBB.min.z.toFixed(4), +_buildInfoBB.min.y.toFixed(4)],
      max: [+_buildInfoBB.max.x.toFixed(4), +_buildInfoBB.max.z.toFixed(4), +_buildInfoBB.max.y.toFixed(4)],
    };
  }

  m.updateWorldMatrix(true, false);
  m.getWorldPosition(_objWorldPos);
  m.getWorldQuaternion(_objWorldQuat);
  const we = new THREE.Euler().setFromQuaternion(_objWorldQuat, 'XYZ');

  return {
    index,
    name: entry.name,
    position: [+(p.x * 1000).toFixed(4), +(p.z * 1000).toFixed(4), +(p.y * 1000).toFixed(4)],
    rotation:  [+(r.x * rad2deg).toFixed(4), +(r.z * rad2deg).toFixed(4), +(r.y * rad2deg).toFixed(4)],
    scale:    [+s.x.toFixed(4), +s.y.toFixed(4), +s.z.toFixed(4)],
    visible:  m.visible,
    parent:   entry.parentLink || null,
    worldPosition: [+(_objWorldPos.x * 1000).toFixed(4), +(_objWorldPos.z * 1000).toFixed(4), +(_objWorldPos.y * 1000).toFixed(4)],
    worldRotation: [+(we.x * rad2deg).toFixed(4), +(we.z * rad2deg).toFixed(4), +(we.y * rad2deg).toFixed(4)],
    worldBB,
  };
}

// ============================================================
// buildDeviceInfo
// ============================================================
function buildDeviceInfo(dev) {
  const rg = dev.rootGroup;
  rg.updateWorldMatrix(true, false);
  rg.getWorldPosition(_objWorldPos);
  rg.getWorldQuaternion(_objWorldQuat);
  const we = new THREE.Euler().setFromQuaternion(_objWorldQuat, 'XYZ');
  return {
    id: dev.id,
    name: dev.name,
    config: dev.configFile,
    active: dev === State.activeDevice,
    numJoints: dev.sliderJointMap.length,
    joints: dev.sliderJointMap.map(ji => +(dev.apiSign[ji] * dev.jointAngles[ji] * rad2deg).toFixed(4)),
    jointNames: dev.sliderJointMap.map(ji => dev.config.joints[ji].name),
    position: [+(rg.position.x * 1000).toFixed(4), +(rg.position.z * 1000).toFixed(4), +(rg.position.y * 1000).toFixed(4)],
    rotation: [+(rg.rotation.x * rad2deg).toFixed(4), +(rg.rotation.z * rad2deg).toFixed(4), +(rg.rotation.y * rad2deg).toFixed(4)],
    worldPosition: [+(_objWorldPos.x * 1000).toFixed(4), +(_objWorldPos.z * 1000).toFixed(4), +(_objWorldPos.y * 1000).toFixed(4)],
    worldRotation: [+(we.x * rad2deg).toFixed(4), +(we.z * rad2deg).toFixed(4), +(we.y * rad2deg).toFixed(4)],
    deviceType: dev.type || 'serial',
    parent: dev.parentLink || null,
    isKappa: dev.isKappaGeometry || false,
    mode: dev.ikMode ? 'IK' : 'FK',
    links: Object.keys(dev.linkToJoint || {}),
    ...(dev.type === 'hexapod' ? { platformPose: [...dev.platformPose] } : {}),
  };
}

// ============================================================
// findSTLEntry
// ============================================================
export function findSTLEntry(data) {
  if (data.index !== undefined) return State.importedSTLs[data.index] || null;
  if (data.name)                return State.importedSTLs.find(e => e.name === data.name) || null;
  if (data.object)              return State.importedSTLs.find(e => e.name === data.object) || null;
  return null;
}

// ============================================================
// applyIKTarget
// ============================================================
export function applyIKTarget(dev, data) {
  if (Array.isArray(data.position) && data.position.length === 3) {
    dev.ikTarget.position.set(data.position[0] / 1000, data.position[2] / 1000, data.position[1] / 1000);
  }
  if (Array.isArray(data.orientation) && data.orientation.length === 3) {
    const relQuat = relQuatFromPyEuler(data.orientation[0], data.orientation[1], data.orientation[2]);
    dev.ikTargetQuat.copy(relQuat).multiply(dev.homeQuaternion);
    dev.ikTargetEuler.setFromQuaternion(dev.ikTargetQuat, 'YZX');
    dev.ikTarget.quaternion.copy(dev.ikTargetQuat);
  }
  syncIKSliders(dev);
}

// ============================================================
// syncIKAfterFK — helper to update IK target after FK changes
// ============================================================
function syncIKAfterFK(dev) {
  if (dev.ikMode) {
    State.scene.updateMatrixWorld(true);
    dev.ikTarget.position.copy(getEEWorldPosition(dev));
    dev.ikTargetQuat.copy(getEEWorldQuaternion(dev));
    dev.ikTargetEuler.setFromQuaternion(dev.ikTargetQuat, 'YZX');
    dev.ikTarget.quaternion.copy(dev.ikTargetQuat);
    syncIKSliders(dev);
  }
}

// ============================================================
// _applyTranslation — translate an Object3D by a delta
//   delta: [dx, dy, dz] in mm (API Z-up convention)
//   space: 'parent' | 'local' | 'world'
// ============================================================
const _parentRotQ = new THREE.Quaternion();
const _worldDelta = new THREE.Vector3();

function _applyTranslation(obj, delta, space) {
  // API [x, y, z] Z-up → Three.js [x, z, y] Y-up
  const tdx = delta[0] / 1000;
  const tdy = delta[2] / 1000;
  const tdz = delta[1] / 1000;

  if (space === 'local') {
    obj.translateX(tdx);
    obj.translateY(tdy);
    obj.translateZ(tdz);
  } else if (space === 'world') {
    _worldDelta.set(tdx, tdy, tdz);
    if (obj.parent) {
      obj.parent.updateWorldMatrix(true, false);
      _parentRotQ.setFromRotationMatrix(obj.parent.matrixWorld).invert();
      _worldDelta.applyQuaternion(_parentRotQ);
    }
    obj.position.add(_worldDelta);
  } else {
    // 'parent' (default) — position is already in parent space
    obj.position.x += tdx;
    obj.position.y += tdy;
    obj.position.z += tdz;
  }
}

// ============================================================
// _applyRotation — rotate an Object3D by a delta
//   delta: [rx, ry, rz] in degrees (API Z-up convention)
//   space: 'parent' | 'local' | 'world'
// ============================================================
const _deltaQ = new THREE.Quaternion();
const _parentQ = new THREE.Quaternion();

function _applyRotation(obj, delta, space) {
  // API [rx, ry, rz] → Three.js Euler(rx, rz, ry) with Y/Z swap
  const euler = new THREE.Euler(
    delta[0] * deg2rad,
    delta[2] * deg2rad,
    delta[1] * deg2rad,
    'XYZ'
  );
  _deltaQ.setFromEuler(euler);

  if (space === 'local') {
    // Post-multiply: rotate in object's own frame
    obj.quaternion.multiply(_deltaQ);
  } else if (space === 'world') {
    // Convert world delta to parent-local, then pre-multiply
    if (obj.parent) {
      obj.parent.updateWorldMatrix(true, false);
      _parentQ.setFromRotationMatrix(obj.parent.matrixWorld);
      // localDelta = parentInv * worldDelta * parent
      const pInv = _parentQ.clone().invert();
      const localDelta = pInv.multiply(_deltaQ).multiply(_parentQ);
      obj.quaternion.premultiply(localDelta);
    } else {
      obj.quaternion.premultiply(_deltaQ);
    }
  } else {
    // 'parent' (default) — pre-multiply to rotate in parent's frame
    obj.quaternion.premultiply(_deltaQ);
  }
}

// ============================================================
// COMMANDS — the WebSocket command reference
// ============================================================
// Served by the `help` command and used by the macro editor to validate a
// verb before it is dispatched, so a typo is caught before anything moves.
export const COMMANDS = {
  // Device
  getState:         { params: 'device?', description: 'Get device state (joints, EE, mode, collisions)' },
  listDevices:      { params: '', description: 'List all loaded devices' },
  getDevice:        { params: 'device?', description: 'Get detailed info for a single device' },
  addDevice:        { params: 'config', description: 'Load a new device from config file' },
  removeDevice:     { params: 'device?', description: 'Remove a device from scene' },
  renameDevice:     { params: 'device?, name', description: 'Rename a device' },
  setActiveDevice:  { params: 'device', description: 'Set the active device' },
  setDeviceOrigin:  { params: 'device?, position?, rotation?', description: 'Set device world position/rotation (mm, deg)' },
  translateDevice:  { params: 'device?, delta, space?', description: 'Translate device by [dx,dy,dz] mm in parent|local|world space' },
  rotateDevice:     { params: 'device?, delta, space?', description: 'Rotate device by [rx,ry,rz] deg in parent|local|world space' },
  setDeviceParent:  { params: 'device?, parent', description: 'Parent device to a link (e.g. "dev_0:L3") or null for world' },
  listConfigs:      { params: '', description: 'List available config files' },
  // Joints
  setJoints:        { params: 'device?, angles[]', description: 'Set all joint angles (degrees)' },
  setSingleJoint:   { params: 'device?, index, angle', description: 'Set one joint angle (degrees)' },
  home:             { params: 'device?', description: 'Reset all joints to 0 / platform to home' },
  demoPose:         { params: 'device?', description: 'Apply demo pose from config' },
  // Hexapod
  setPlatformPose:  { params: 'device?, pose[6]', description: 'Set hexapod platform pose [x,y,z,rx,ry,rz] (mm, deg)' },
  hexapodFK:        { params: 'device?, pose?[6]', description: 'FK: platform pose → leg lengths (mm). Uses current pose if omitted' },
  hexapodIK:        { params: 'device?, legLengths[6]', description: 'IK: leg lengths (mm) → platform pose' },
  getLegLengths:    { params: 'device?', description: 'Get current leg lengths (mm) for hexapod' },
  setLegLengths:    { params: 'device?, legLengths[6]', description: 'Set hexapod pose by specifying leg lengths (mm)' },
  // Kappa
  setVirtualAngles: { params: 'device?, chi?, theta?, phi?', description: 'Set kappa virtual angles (degrees)' },
  getVirtualAngles: { params: 'device?', description: 'Get current kappa virtual angles' },
  setKappaSign:     { params: 'device?, positive?', description: 'Toggle or set kappa sign' },
  // IK
  setMode:          { params: 'device?, mode', description: 'Set FK or IK mode' },
  setIKTarget:      { params: 'device?, position?, orientation?', description: 'Set IK target (mm, deg)' },
  moveTo:           { params: 'device?, position?, orientation?', description: 'Switch to IK and set target' },
  // Coordinate transforms
  worldToLocal:     { params: 'device?, position?, orientation?', description: 'Transform world-frame position/orientation to device-local frame (mm, deg)' },
  // Collision
  setCollision:     { params: 'enabled?', description: 'Toggle or set collision detection' },
  setCollisionHeadless: { params: 'enabled?', description: 'Run collision checks off the render loop (not capped by frame rate)' },
  getCollisions:    { params: '', description: 'Get current collision pairs' },
  // Objects
  listObjects:      { params: '', description: 'List all imported objects' },
  getObject:        { params: 'index|name|object', description: 'Get info for one object' },
  setObject:        { params: 'index|name, position?, rotation?, scale?, visible?, parent?, color?, name?, space?', description: 'Modify an object (space: local|world)' },
  addPrimitive:     { params: 'type', description: 'Add cube, sphere, or cylinder' },
  removeObject:     { params: 'index|name|object', description: 'Remove an object' },
  duplicateObject:  { params: 'index|name|object', description: 'Duplicate an object' },
  resetObjectRotation: { params: 'index|name|object', description: 'Reset object rotation to identity' },
  resetObjectScale:    { params: 'index|name|object', description: 'Reset object scale to 1' },
  translateObject:     { params: 'index|name, delta, space?', description: 'Translate object by [dx,dy,dz] mm in parent|local|world space' },
  rotateObject:        { params: 'index|name, delta, space?', description: 'Rotate object by [rx,ry,rz] deg in parent|local|world space' },
  // Visualization
  setLabels:        { params: 'enabled?', description: 'Toggle or set label visibility' },
  setOrigins:       { params: 'enabled?', description: 'Toggle or set joint origin axes for all devices' },
  setChain:         { params: 'device?, enabled?', description: 'Toggle or set chain visualization' },
  setDeviceTransparency: { params: 'device?, transparency|opacity', description: 'Fade a device: transparency 0-100 %, or opacity 0-1' },
  setOrtho:         { params: 'enabled?', description: 'Toggle or set orthographic camera' },
  // Camera
  captureImage:     { params: 'camera?{position,target,up,fov,width,height}, clean?, background?, exposure?, format?', description: 'Render one frame from an exact camera; returns base64 image and K' },
  addObject:        { params: 'data (base64), format? (glb|stl), name?, position?, scale?, color?, material?{opacity,roughness,metalness}', description: 'Add a mesh sent as bytes' },
  getCamera:        { params: '', description: 'Get camera position and target (mm)' },
  setCamera:        { params: 'position?, target?', description: 'Set camera position and/or target (mm)' },
  snapCamera:       { params: 'view', description: 'Snap to axis view (+X,-X,+Y,-Y,+Z,-Z,top,bottom,front,back,left,right,iso)' },
  // Scene
  getSceneState:    { params: '', description: 'Get full scene state (devices, objects, camera)' },
  getStats:         { params: 'frames?, device?, transparency?', description: 'Benchmark frame time (blocks the viewer while it runs)' },
  saveScene:        { params: '', description: 'Trigger scene file download in viewer' },
  help:             { params: '', description: 'List all available commands' },
};

// ============================================================
// handleCommand
// ============================================================
export function handleCommand(data) {
  const cmd = data.cmd;
  if (!cmd) return;

  const collisionBtn    = document.getElementById('collisionBtn');
  const collisionInfoEl = document.getElementById('collision-info');
  const dev = resolveTargetDevice(data);

  // ── Device queries ──────────────────────────────────────────

  if (cmd === 'getState') {
    wsSend({ ...buildState(dev), _reqId: data._reqId });

  } else if (cmd === 'listDevices') {
    wsSend({
      type: 'devices',
      devices: State.devices.map(d => buildDeviceInfo(d)),
    });

  } else if (cmd === 'getDevice') {
    if (dev) {
      wsSend({ type: 'device', ...buildDeviceInfo(dev) });
    } else {
      wsSend({ type: 'error', error: 'Device not found' });
    }

  // ── Device management ───────────────────────────────────────

  } else if (cmd === 'addDevice') {
    if (data.config) {
      loadDevice(data.config).then(newDev => {
        State.devices.push(newDev);
        if (newDev.type === 'hexapod') updateHexapodPose(newDev);
        else updateFK(newDev);
        rebuildDeviceList();
        rebuildParentDropdown();
        rebuildDeviceParentDropdown();
        wsSend({ type: 'deviceAdded', ...buildDeviceInfo(newDev) });
      }).catch(err => {
        wsSend({ type: 'error', error: `Failed to load device: ${err.message}` });
      });
    }

  } else if (cmd === 'removeDevice') {
    if (!dev) { wsSend({ type: 'error', error: 'Device not found' }); return; }
    if (State.devices.length <= 1) { wsSend({ type: 'error', error: 'Cannot remove last device' }); return; }
    const info = buildDeviceInfo(dev);
    removeDevice(dev);
    wsSend({ type: 'deviceRemoved', device: info.name, id: info.id });

  } else if (cmd === 'renameDevice') {
    if (!dev) { wsSend({ type: 'error', error: 'Device not found' }); return; }
    if (data.name && typeof data.name === 'string') {
      dev.name = data.name.trim();
      rebuildDeviceList();
    }
    wsSend({ type: 'device', ...buildDeviceInfo(dev) });

  } else if (cmd === 'setActiveDevice') {
    const target = State.devices.find(d => d.name === data.device || d.id === data.device);
    if (target) {
      _setActiveDeviceFn(target);
      wsSend(buildState(target));
    } else {
      wsSend({ type: 'error', error: 'Device not found' });
    }

  } else if (cmd === 'setDeviceOrigin') {
    if (!dev) { wsSend({ type: 'error', error: 'Device not found' }); return; }
    if (Array.isArray(data.position) && data.position.length === 3) {
      dev.rootGroup.position.set(data.position[0] / 1000, data.position[2] / 1000, data.position[1] / 1000);
    }
    if (Array.isArray(data.rotation) && data.rotation.length === 3) {
      dev.rootGroup.rotation.set(data.rotation[0] * deg2rad, data.rotation[2] * deg2rad, data.rotation[1] * deg2rad);
    }
    wsSend(buildState(dev));

  } else if (cmd === 'translateDevice') {
    if (!dev) { wsSend({ type: 'error', error: 'Device not found' }); return; }
    if (!Array.isArray(data.delta) || data.delta.length !== 3) {
      wsSend({ type: 'error', error: 'delta must be [dx, dy, dz] in mm' }); return;
    }
    _applyTranslation(dev.rootGroup, data.delta, data.space || 'parent');
    wsSend({ type: 'device', ...buildDeviceInfo(dev) });

  } else if (cmd === 'rotateDevice') {
    if (!dev) { wsSend({ type: 'error', error: 'Device not found' }); return; }
    if (!Array.isArray(data.delta) || data.delta.length !== 3) {
      wsSend({ type: 'error', error: 'delta must be [rx, ry, rz] in degrees' }); return;
    }
    _applyRotation(dev.rootGroup, data.delta, data.space || 'parent');
    wsSend({ type: 'device', ...buildDeviceInfo(dev) });

  } else if (cmd === 'setDeviceParent') {
    if (!dev) { wsSend({ type: 'error', error: 'Device not found' }); return; }
    const parentVal = data.parent !== undefined ? data.parent : null;
    setDeviceParent(dev, parentVal);
    rebuildDeviceParentDropdown();
    wsSend({ type: 'device', ...buildDeviceInfo(dev) });

  } else if (cmd === 'listConfigs') {
    // Return available config files
    wsSend({
      type: 'configs',
      configs: _availableConfigs,
    });

  // ── Joint control ───────────────────────────────────────────

  } else if (cmd === 'setJoints') {
    if (!dev) return;
    const angles = data.angles;
    if (Array.isArray(angles) && angles.length === dev.sliderJointMap.length) {
      for (let si = 0; si < dev.sliderJointMap.length; si++) {
        const ji = dev.sliderJointMap[si];
        dev.jointAngles[ji] = dev.apiSign[ji] * angles[si] * deg2rad;
      }
      clampJoints(dev);
      updateFK(dev);
      updateSliders(dev);
      syncIKAfterFK(dev);
      wsSend(buildState(dev));
    }

  } else if (cmd === 'home') {
    if (!dev) return;
    if (dev.type === 'hexapod') {
      dev.platformPose.fill(0);
      updateHexapodPose(dev);
      if (dev === State.activeDevice) buildControlPanel(dev);
      wsSend(buildState(dev));
      return;
    }
    for (let i = 0; i < dev.numJoints; i++) dev.jointAngles[i] = 0;
    updateFK(dev);
    updateSliders(dev);
    syncIKAfterFK(dev);
    wsSend(buildState(dev));

  } else if (cmd === 'setSingleJoint') {
    if (!dev) return;
    const idx   = data.index;
    const angle = data.angle;
    if (idx >= 0 && idx < dev.sliderJointMap.length && typeof angle === 'number') {
      const ji = dev.sliderJointMap[idx];
      dev.jointAngles[ji] = dev.apiSign[ji] * angle * deg2rad;
      clampJoints(dev);
      updateFK(dev);
      updateSliders(dev);
      syncIKAfterFK(dev);
      wsSend(buildState(dev));
    }

  } else if (cmd === 'setPlatformPose') {
    if (!dev || dev.type !== 'hexapod') {
      wsSend({ type: 'error', error: 'Device is not a hexapod' }); return;
    }
    const pose = data.pose;
    if (Array.isArray(pose) && pose.length === 6) {
      for (let i = 0; i < 6; i++) dev.platformPose[i] = pose[i];
      updateHexapodPose(dev);
      if (dev === State.activeDevice) buildControlPanel(dev);
      wsSend(buildState(dev));
    }

  } else if (cmd === 'hexapodFK') {
    if (!dev || dev.type !== 'hexapod') {
      wsSend({ type: 'error', error: 'Device is not a hexapod' }); return;
    }
    const pose = data.pose || [...dev.platformPose];
    if (!Array.isArray(pose) || pose.length !== 6) {
      wsSend({ type: 'error', error: 'pose must be [x,y,z,rx,ry,rz]' }); return;
    }
    const lengths = computeLegLengthsFromPose(dev, pose).map(l => +(l * 1000).toFixed(4));
    wsSend({ type: 'hexapodFK', device: dev.name, pose, legLengths: lengths });

  } else if (cmd === 'hexapodIK') {
    if (!dev || dev.type !== 'hexapod') {
      wsSend({ type: 'error', error: 'Device is not a hexapod' }); return;
    }
    const lengths = data.legLengths;
    if (!Array.isArray(lengths) || lengths.length !== 6) {
      wsSend({ type: 'error', error: 'legLengths must be [l1,l2,l3,l4,l5,l6] in mm' }); return;
    }
    const lengthsM = lengths.map(l => l / 1000);
    const pose = solveHexapodFK(dev, lengthsM);
    const finalLengths = computeLegLengthsFromPose(dev, pose).map(l => +(l * 1000).toFixed(4));
    wsSend({ type: 'hexapodIK', device: dev.name, pose: pose.map(v => +v.toFixed(4)), legLengths: finalLengths });

  } else if (cmd === 'getLegLengths') {
    if (!dev || dev.type !== 'hexapod') {
      wsSend({ type: 'error', error: 'Device is not a hexapod' }); return;
    }
    const lengths = computeLegLengthsFromPose(dev, dev.platformPose).map(l => +(l * 1000).toFixed(4));
    wsSend({ type: 'legLengths', device: dev.name, platformPose: [...dev.platformPose], legLengths: lengths });

  } else if (cmd === 'setLegLengths') {
    if (!dev || dev.type !== 'hexapod') {
      wsSend({ type: 'error', error: 'Device is not a hexapod' }); return;
    }
    const lengths = data.legLengths;
    if (!Array.isArray(lengths) || lengths.length !== 6) {
      wsSend({ type: 'error', error: 'legLengths must be [l1,l2,l3,l4,l5,l6] in mm' }); return;
    }
    const lengthsM = lengths.map(l => l / 1000);
    const pose = solveHexapodFK(dev, lengthsM);
    for (let i = 0; i < 6; i++) dev.platformPose[i] = pose[i];
    updateHexapodPose(dev);
    if (dev === State.activeDevice) buildControlPanel(dev);
    wsSend(buildState(dev));

  } else if (cmd === 'demoPose') {
    if (!dev) return;
    if (dev.type === 'hexapod') {
      if (dev.config.demoPose) {
        for (let i = 0; i < 6; i++) dev.platformPose[i] = dev.config.demoPose[i] || 0;
        updateHexapodPose(dev);
        if (dev === State.activeDevice) buildControlPanel(dev);
      }
      wsSend(buildState(dev));
      return;
    }
    if (dev.isKappaGeometry) {
      for (let i = 0; i < dev.numJoints; i++) dev.jointAngles[i] = 0;
      dev.jointAngles[dev.kappaJointIdx] = -134.6 * deg2rad;
      dev.jointAngles[dev.thetaJointIdx] = -33.5 * deg2rad;
      dev.jointAngles[dev.phiJointIdx]   = -146.9 * deg2rad;
    } else if (dev.config.demoPose) {
      const pose = dev.config.demoPose;
      for (let i = 0; i < dev.numJoints && i < pose.length; i++) {
        dev.jointAngles[i] = pose[i] * deg2rad;
      }
    }
    updateFK(dev);
    updateSliders(dev);
    syncIKAfterFK(dev);
    wsSend(buildState(dev));

  // ── Hexapod commands ────────────────────────────────────────

  } else if (cmd === 'setPlatformPose') {
    if (!dev || dev.type !== 'hexapod') {
      wsSend({ type: 'error', error: 'Device is not a hexapod' }); return;
    }
    const pose = data.pose;
    if (Array.isArray(pose) && pose.length === 6) {
      for (let i = 0; i < 6; i++) dev.platformPose[i] = pose[i];
      updateHexapodPose(dev);
      if (dev === State.activeDevice) buildControlPanel(dev);
      wsSend(buildState(dev));
    }

  } else if (cmd === 'hexapodFK') {
    if (!dev || dev.type !== 'hexapod') {
      wsSend({ type: 'error', error: 'Device is not a hexapod' }); return;
    }
    const pose = data.pose || [...dev.platformPose];
    if (!Array.isArray(pose) || pose.length !== 6) {
      wsSend({ type: 'error', error: 'pose must be [x,y,z,rx,ry,rz]' }); return;
    }
    const lengths = computeLegLengthsFromPose(dev, pose).map(l => +(l * 1000).toFixed(4));
    wsSend({ type: 'hexapodFK', device: dev.name, pose, legLengths: lengths });

  } else if (cmd === 'hexapodIK') {
    if (!dev || dev.type !== 'hexapod') {
      wsSend({ type: 'error', error: 'Device is not a hexapod' }); return;
    }
    const lengths = data.legLengths;
    if (!Array.isArray(lengths) || lengths.length !== 6) {
      wsSend({ type: 'error', error: 'legLengths must be [l1,l2,l3,l4,l5,l6] in mm' }); return;
    }
    const lengthsM = lengths.map(l => l / 1000);
    const pose = solveHexapodFK(dev, lengthsM);
    const finalLengths = computeLegLengthsFromPose(dev, pose).map(l => +(l * 1000).toFixed(4));
    wsSend({ type: 'hexapodIK', device: dev.name, pose: pose.map(v => +v.toFixed(4)), legLengths: finalLengths });

  } else if (cmd === 'getLegLengths') {
    if (!dev || dev.type !== 'hexapod') {
      wsSend({ type: 'error', error: 'Device is not a hexapod' }); return;
    }
    const lengths = computeLegLengthsFromPose(dev, dev.platformPose).map(l => +(l * 1000).toFixed(4));
    wsSend({ type: 'legLengths', device: dev.name, platformPose: [...dev.platformPose], legLengths: lengths });

  } else if (cmd === 'setLegLengths') {
    if (!dev || dev.type !== 'hexapod') {
      wsSend({ type: 'error', error: 'Device is not a hexapod' }); return;
    }
    const lengths = data.legLengths;
    if (!Array.isArray(lengths) || lengths.length !== 6) {
      wsSend({ type: 'error', error: 'legLengths must be [l1,l2,l3,l4,l5,l6] in mm' }); return;
    }
    const lengthsM = lengths.map(l => l / 1000);
    const pose = solveHexapodFK(dev, lengthsM);
    for (let i = 0; i < 6; i++) dev.platformPose[i] = pose[i];
    updateHexapodPose(dev);
    if (dev === State.activeDevice) buildControlPanel(dev);
    wsSend(buildState(dev));

  // ── Kappa virtual angles ────────────────────────────────────

  } else if (cmd === 'setVirtualAngles') {
    if (!dev || !dev.isKappaGeometry) {
      wsSend({ type: 'error', error: 'Device is not kappa geometry' }); return;
    }
    const chi   = typeof data.chi === 'number'   ? data.chi   : null;
    const theta = typeof data.theta === 'number' ? data.theta : null;
    const phi   = typeof data.phi === 'number'   ? data.phi   : null;
    // Read current virtual angles
    const sign = dev.kappaSignPositive ? 1 : -1;
    const curKappaDeg = sign * dev.jointAngles[dev.kappaJointIdx] * rad2deg;
    const curChi = -kappaToEuler(dev, curKappaDeg).chi;
    const curComp = getCompensation(dev, curKappaDeg);
    const curTheta = sign * dev.kappaThetaSign * dev.jointAngles[dev.thetaJointIdx] * rad2deg - curComp.theta + 90;
    const curPhi   = sign * dev.kappaThetaSign * dev.jointAngles[dev.phiJointIdx]   * rad2deg - curComp.phi + 90;
    // Use provided values or fall back to current
    const newChi   = chi   !== null ? chi   : curChi;
    const newTheta = theta !== null ? theta : curTheta;
    const newPhi   = phi   !== null ? phi   : curPhi;
    const result = eulerToKappa(dev, -newChi);
    if (!result) { wsSend({ type: 'error', error: 'Chi value out of range' }); return; }
    const comp = getCompensation(dev, result.kappa);
    dev.jointAngles[dev.kappaJointIdx] = sign * result.kappa * deg2rad;
    dev.jointAngles[dev.thetaJointIdx] = sign * dev.kappaThetaSign * (newTheta - 90 + comp.theta) * deg2rad;
    dev.jointAngles[dev.phiJointIdx]   = sign * dev.kappaThetaSign * (newPhi - 90 + comp.phi) * deg2rad;
    clampJoints(dev);
    updateFK(dev);
    updateSliders(dev);
    updateVirtualAngles(dev);
    syncIKAfterFK(dev);
    wsSend(buildState(dev));

  } else if (cmd === 'getVirtualAngles') {
    if (!dev || !dev.isKappaGeometry) {
      wsSend({ type: 'error', error: 'Device is not kappa geometry' }); return;
    }
    const sign = dev.kappaSignPositive ? 1 : -1;
    const kappaDeg = sign * dev.jointAngles[dev.kappaJointIdx] * rad2deg;
    const chiDeg = -kappaToEuler(dev, kappaDeg).chi;
    const comp = getCompensation(dev, kappaDeg);
    const thetaDeg = sign * dev.kappaThetaSign * dev.jointAngles[dev.thetaJointIdx] * rad2deg - comp.theta + 90;
    const phiDeg   = sign * dev.kappaThetaSign * dev.jointAngles[dev.phiJointIdx]   * rad2deg - comp.phi + 90;
    wsSend({
      type: 'virtualAngles',
      device: dev.name,
      chi: +chiDeg.toFixed(2),
      theta: +thetaDeg.toFixed(2),
      phi: +phiDeg.toFixed(2),
      kappaSign: dev.kappaSignPositive ? '+' : '-',
    });

  } else if (cmd === 'setKappaSign') {
    if (!dev || !dev.isKappaGeometry) {
      wsSend({ type: 'error', error: 'Device is not kappa geometry' }); return;
    }
    if (data.positive !== undefined) {
      dev.kappaSignPositive = !!data.positive;
    } else {
      dev.kappaSignPositive = !dev.kappaSignPositive;
    }
    const btn = document.getElementById('kappaSignBtn');
    if (btn) {
      btn.textContent = dev.kappaSignPositive ? '\u03BA Sign: +' : '\u03BA Sign: \u2212';
      btn.classList.toggle('active', dev.kappaSignPositive);
    }
    updateVirtualAngles(dev);
    wsSend(buildState(dev));

  // ── IK control ──────────────────────────────────────────────

  } else if (cmd === 'setMode') {
    if (!dev) return;
    if (data.mode === 'FK' || data.mode === 'IK') {
      setIKMode(dev, data.mode === 'IK');
      wsSend(buildState(dev));
    }

  } else if (cmd === 'setIKTarget') {
    if (!dev) return;
    applyIKTarget(dev, data);
    wsSend(buildState(dev));

  } else if (cmd === 'moveTo') {
    if (!dev) return;
    if (!dev.ikMode) setIKMode(dev, true);
    applyIKTarget(dev, data);
    wsSend(buildState(dev));

  // ── Coordinate transforms ──────────────────────────────────

  } else if (cmd === 'worldToLocal') {
    if (!dev) { wsSend({ type: 'error', error: 'Device not found', _reqId: data._reqId }); return; }
    State.scene.updateMatrixWorld(true);
    const rg = dev.rootGroup;

    let localPos = null;
    if (Array.isArray(data.position) && data.position.length === 3) {
      const wp = new THREE.Vector3(data.position[0] / 1000, data.position[2] / 1000, data.position[1] / 1000);
      rg.worldToLocal(wp);
      localPos = [+(wp.x * 1000).toFixed(4), +(wp.z * 1000).toFixed(4), +(wp.y * 1000).toFixed(4)];
    }

    let localOri = null;
    if (Array.isArray(data.orientation) && data.orientation.length === 3) {
      const worldQ = new THREE.Quaternion().setFromEuler(
        new THREE.Euler(data.orientation[0] * deg2rad, data.orientation[2] * deg2rad, data.orientation[1] * deg2rad, 'XYZ'));
      const devQ = new THREE.Quaternion();
      rg.getWorldQuaternion(devQ);
      const localQ = devQ.invert().multiply(worldQ);
      const localE = new THREE.Euler().setFromQuaternion(localQ, 'XYZ');
      localOri = [+(localE.x * rad2deg).toFixed(4), +(localE.z * rad2deg).toFixed(4), +(localE.y * rad2deg).toFixed(4)];
    }

    wsSend({
      type: 'worldToLocal',
      device: dev.name,
      position: localPos,
      orientation: localOri,
      _reqId: data._reqId,
    });

  // ── Collision ───────────────────────────────────────────────

  } else if (cmd === 'setCollision') {
    const on = data.enabled !== undefined ? !!data.enabled : !State.collisionEnabled;
    if (on !== State.collisionEnabled) {
      State.setCollisionEnabled(on);
      collisionBtn.textContent = `Collision: ${on ? 'ON' : 'OFF'}`;
      collisionBtn.classList.toggle('active', on);
      collisionInfoEl.style.display = on ? 'block' : 'none';
      if (!on) clearCollisionHighlights();
      updateCollisionLoop();
    }
    wsSend(buildState(dev));

  } else if (cmd === 'setCollisionHeadless') {
    const on = data.enabled !== undefined ? !!data.enabled : !isCollisionHeadless();
    setCollisionHeadless(on);
    const btn = document.getElementById('headlessCollisionBtn');
    btn.textContent = `Headless: ${on ? 'ON' : 'OFF'}`;
    btn.classList.toggle('active', on);
    wsSend({ type: 'collisionHeadless', enabled: on, collisionEnabled: State.collisionEnabled });

  } else if (cmd === 'getCollisions') {
    wsSend({
      type: 'collisions',
      enabled: State.collisionEnabled,
      headless: isCollisionHeadless(),
      collision: State.collisionEnabled && State.lastCollisions.length > 0,
      pairs: State.collisionEnabled ? State.lastCollisions.map(c => ({ link: c.linkName, object: c.stlName })) : [],
    });

  // ── Object queries ──────────────────────────────────────────

  } else if (cmd === 'listObjects') {
    wsSend({
      type: 'objects',
      objects: State.importedSTLs.map((e, i) => buildObjectInfo(e, i)),
    });

  } else if (cmd === 'getObject') {
    const entry = findSTLEntry(data);
    if (!entry) { wsSend({ type: 'error', error: 'Object not found' }); return; }
    const idx = State.importedSTLs.indexOf(entry);
    wsSend({ type: 'object', ...buildObjectInfo(entry, idx) });

  // ── Object manipulation ─────────────────────────────────────

  } else if (cmd === 'setObject') {
    const entry = findSTLEntry(data);
    if (!entry) { wsSend({ type: 'error', error: 'Object not found' }); return; }
    if (data.visible !== undefined) {
      entry.mesh.visible = !!data.visible;
      syncSTLVisibility(entry);
    }
    if (data.space === 'world') {
      if (Array.isArray(data.position) && data.position.length === 3) {
        const wp = new THREE.Vector3(data.position[0] / 1000, data.position[2] / 1000, data.position[1] / 1000);
        entry.mesh.parent.updateWorldMatrix(true, false);
        wp.applyMatrix4(new THREE.Matrix4().copy(entry.mesh.parent.matrixWorld).invert());
        entry.mesh.position.copy(wp);
      }
      if (Array.isArray(data.rotation) && data.rotation.length === 3) {
        const wq = new THREE.Quaternion().setFromEuler(new THREE.Euler(
          data.rotation[0] * deg2rad, data.rotation[2] * deg2rad, data.rotation[1] * deg2rad, 'XYZ'));
        entry.mesh.parent.updateWorldMatrix(true, false);
        const pq = new THREE.Quaternion().setFromRotationMatrix(entry.mesh.parent.matrixWorld).invert();
        entry.mesh.quaternion.copy(pq.multiply(wq));
      }
    } else {
      if (Array.isArray(data.position) && data.position.length === 3) {
        entry.mesh.position.set(data.position[0] / 1000, data.position[2] / 1000, data.position[1] / 1000);
      }
      if (Array.isArray(data.rotation) && data.rotation.length === 3) {
        entry.mesh.rotation.set(data.rotation[0] * deg2rad, data.rotation[2] * deg2rad, data.rotation[1] * deg2rad);
      }
    }
    if (Array.isArray(data.scale) && data.scale.length === 3) {
      entry.mesh.scale.set(data.scale[0], data.scale[1], data.scale[2]);
    }
    if (data.parent !== undefined) {
      setSTLParent(entry, data.parent, false);
    }
    if (data.color !== undefined) {
      const c = new THREE.Color(data.color);
      entry.mesh.material.color.copy(c);
      entry.color = c.getHex();
    }
    if (data.name !== undefined && typeof data.name === 'string') {
      entry.name = data.name.trim();
      entry.label.element.textContent = entry.name;
    }
    const idx = State.importedSTLs.indexOf(entry);
    wsSend({ type: 'object', ...buildObjectInfo(entry, idx) });

  } else if (cmd === 'addPrimitive') {
    const ptype = (data.type || data.primitive || 'cube').toLowerCase();
    if (!['cube', 'sphere', 'cylinder'].includes(ptype)) {
      wsSend({ type: 'error', error: 'Invalid primitive type. Use: cube, sphere, cylinder' }); return;
    }
    addPrimitive(ptype);
    const entry = State.importedSTLs[State.importedSTLs.length - 1];
    const idx = State.importedSTLs.length - 1;
    wsSend({ type: 'objectAdded', ...buildObjectInfo(entry, idx) });

  } else if (cmd === 'addObject') {
    // Add a mesh sent as base64 (GLB with vertex colours, or STL). Geometry is in
    // three.js units (metres, Y-up) unless `scale` says otherwise; `position` is
    // in API mm like setObject.
    const fmt = (data.format || 'glb').toLowerCase();
    if (!data.data) { wsSend({ type: 'error', error: 'addObject needs data (base64)', _reqId: data._reqId }); return; }
    const bin = atob(data.data);
    const bytes = new Uint8Array(bin.length);
    for (let i = 0; i < bin.length; i++) bytes[i] = bin.charCodeAt(i);
    const p = Array.isArray(data.position) && data.position.length === 3
      ? [data.position[0] / 1000, data.position[2] / 1000, data.position[1] / 1000] : [0, 0, 0];
    let color;
    if (typeof data.color === 'string') color = parseInt(data.color.replace('#', ''), 16);
    else if (typeof data.color === 'number') color = data.color;
    addObjectFromBuffer(bytes.buffer, fmt, data.name || `object_${State.importedSTLs.length}`, {
      position: p, scale: data.scale, color, material: data.material,
    }).then((entry) => {
      wsSend({ type: 'objectAdded', ...buildObjectInfo(entry, State.importedSTLs.indexOf(entry)), _reqId: data._reqId });
    }).catch((e) => {
      wsSend({ type: 'error', error: `addObject failed: ${e.message}`, _reqId: data._reqId });
    });

  } else if (cmd === 'removeObject') {
    const entry = findSTLEntry(data);
    if (!entry) { wsSend({ type: 'error', error: 'Object not found' }); return; }
    const info = buildObjectInfo(entry, State.importedSTLs.indexOf(entry));
    // Deselect if selected
    if (State.selectedSTL === entry) deselectSTL();
    // Remove mesh from scene
    entry.mesh.removeFromParent();
    if (entry.mesh.geometry) entry.mesh.geometry.dispose();
    if (entry.mesh.material) entry.mesh.material.dispose();
    // Remove from registry
    const si = State.importedSTLs.indexOf(entry);
    if (si >= 0) State.importedSTLs.splice(si, 1);
    // Remove list item DOM
    const listItems = document.querySelectorAll('#stl-list .stl-item');
    if (listItems[si]) listItems[si].remove();
    wsSend({ type: 'objectRemoved', name: info.name, index: info.index });

  } else if (cmd === 'duplicateObject') {
    const entry = findSTLEntry(data);
    if (!entry) { wsSend({ type: 'error', error: 'Object not found' }); return; }
    duplicateSTL(entry).then(() => {
      const newEntry = State.importedSTLs[State.importedSTLs.length - 1];
      const idx = State.importedSTLs.length - 1;
      wsSend({ type: 'objectAdded', ...buildObjectInfo(newEntry, idx) });
    });

  } else if (cmd === 'resetObjectRotation') {
    const entry = findSTLEntry(data);
    if (!entry) { wsSend({ type: 'error', error: 'Object not found' }); return; }
    entry.mesh.rotation.set(0, 0, 0);
    const idx = State.importedSTLs.indexOf(entry);
    wsSend({ type: 'object', ...buildObjectInfo(entry, idx) });

  } else if (cmd === 'resetObjectScale') {
    const entry = findSTLEntry(data);
    if (!entry) { wsSend({ type: 'error', error: 'Object not found' }); return; }
    entry.mesh.scale.set(1, 1, 1);
    const idx = State.importedSTLs.indexOf(entry);
    wsSend({ type: 'object', ...buildObjectInfo(entry, idx) });

  } else if (cmd === 'translateObject') {
    const entry = findSTLEntry(data);
    if (!entry) { wsSend({ type: 'error', error: 'Object not found' }); return; }
    if (!Array.isArray(data.delta) || data.delta.length !== 3) {
      wsSend({ type: 'error', error: 'delta must be [dx, dy, dz] in mm' }); return;
    }
    _applyTranslation(entry.mesh, data.delta, data.space || 'parent');
    const idx = State.importedSTLs.indexOf(entry);
    wsSend({ type: 'object', ...buildObjectInfo(entry, idx) });

  } else if (cmd === 'rotateObject') {
    const entry = findSTLEntry(data);
    if (!entry) { wsSend({ type: 'error', error: 'Object not found' }); return; }
    if (!Array.isArray(data.delta) || data.delta.length !== 3) {
      wsSend({ type: 'error', error: 'delta must be [rx, ry, rz] in degrees' }); return;
    }
    _applyRotation(entry.mesh, data.delta, data.space || 'parent');
    const idx = State.importedSTLs.indexOf(entry);
    wsSend({ type: 'object', ...buildObjectInfo(entry, idx) });

  // ── Visualization toggles ──────────────────────────────────

  } else if (cmd === 'setDeviceTransparency') {
    // Percent, to match the panel slider and this command's name: 0 is the
    // solid model, 100 fully see-through. `opacity` (0-1) is accepted as an
    // alternative for callers that think in material terms.
    if (!dev) { wsSend({ type: 'error', error: 'Device not found' }); return; }
    let opacity;
    if (data.transparency !== undefined) {
      const pct = Number(data.transparency);
      if (!isFinite(pct)) { wsSend({ type: 'error', error: 'transparency must be a number' }); return; }
      opacity = 1 - pct / 100;
    } else if (data.opacity !== undefined) {
      opacity = Number(data.opacity);
      if (!isFinite(opacity)) { wsSend({ type: 'error', error: 'opacity must be a number' }); return; }
    } else {
      wsSend({ type: 'error', error: 'setDeviceTransparency needs transparency or opacity' });
      return;
    }
    setDeviceOpacity(dev, opacity);
    // Keep the panel honest when the API drives the device it is showing.
    if (dev === State.activeDevice) syncDeviceOpacitySlider(dev);
    wsSend({ type: 'setting', setting: 'deviceTransparency', device: dev.name,
             transparency: Math.round((1 - dev.opacity) * 100), opacity: dev.opacity });

  } else if (cmd === 'setLabels') {
    const on = data.enabled !== undefined ? !!data.enabled : !State.labelsOn;
    State.setLabelsOn(on);
    document.getElementById('labelBtn').textContent = `Labels: ${on ? 'ON' : 'OFF'}`;
    document.getElementById('labelBtn').classList.toggle('active', on);
    for (const d of State.devices) {
      d.meshLabels.forEach(l => l.visible = on);
    }
    for (const e of State.importedSTLs) {
      if (e.label) e.label.visible = on;
    }
    wsSend({ type: 'setting', setting: 'labels', enabled: on });

  } else if (cmd === 'setOrigins') {
    const on = data.enabled !== undefined ? !!data.enabled : !State.originsOn;
    State.setOriginsOn(on);
    document.getElementById('originsBtn').textContent = `Origins: ${on ? 'ON' : 'OFF'}`;
    document.getElementById('originsBtn').classList.toggle('active', on);
    for (const d of State.devices) {
      d.originHelpers.forEach(h => h.visible = on);
      d.originLabels.forEach(l => l.visible = on);
    }
    wsSend({ type: 'setting', setting: 'origins', enabled: on });

  } else if (cmd === 'setChain') {
    if (!dev) return;
    const on = data.enabled !== undefined ? !!data.enabled : !dev.chainVisible;
    dev.chainVisible = on;
    document.getElementById('chainBtn').textContent = `Chain: ${on ? 'ON' : 'OFF'}`;
    document.getElementById('chainBtn').classList.toggle('active', on);
    dev.chainLine.visible = on;
    dev.chainSpheres.forEach(s => s.visible = on);
    if (on) updateChain(dev);
    wsSend({ type: 'setting', setting: 'chain', enabled: on, device: dev.name });

  } else if (cmd === 'setOrtho') {
    const on = data.enabled !== undefined ? !!data.enabled : !State.orthoOn;
    setOrtho(on);
    wsSend({ type: 'setting', setting: 'ortho', enabled: on });

  // ── Camera control ──────────────────────────────────────────

  } else if (cmd === 'getCamera') {
    const cam = State.activeCamera;
    const tgt = State.orbitControls.target;
    wsSend({
      type: 'camera',
      position: [+(cam.position.x * 1000).toFixed(2), +(cam.position.z * 1000).toFixed(2), +(cam.position.y * 1000).toFixed(2)],
      target:   [+(tgt.x * 1000).toFixed(2), +(tgt.z * 1000).toFixed(2), +(tgt.y * 1000).toFixed(2)],
      ortho: State.orthoOn,
      fov: State.camera.fov,
    });

  } else if (cmd === 'setCamera') {
    const cam = State.activeCamera;
    if (Array.isArray(data.position) && data.position.length === 3) {
      cam.position.set(data.position[0] / 1000, data.position[2] / 1000, data.position[1] / 1000);
    }
    if (Array.isArray(data.target) && data.target.length === 3) {
      State.orbitControls.target.set(data.target[0] / 1000, data.target[2] / 1000, data.target[1] / 1000);
    }
    State.orbitControls.update();
    const tgt = State.orbitControls.target;
    wsSend({
      type: 'camera',
      position: [+(cam.position.x * 1000).toFixed(2), +(cam.position.z * 1000).toFixed(2), +(cam.position.y * 1000).toFixed(2)],
      target:   [+(tgt.x * 1000).toFixed(2), +(tgt.z * 1000).toFixed(2), +(tgt.y * 1000).toFixed(2)],
      ortho: State.orthoOn,
    });

  } else if (cmd === 'snapCamera') {
    // Snap camera to an axis view: +X, -X, +Y, -Y, +Z, -Z, or iso
    const view = (data.view || '').toLowerCase();
    const dist = State.activeCamera.position.distanceTo(State.orbitControls.target);
    const tgt = State.orbitControls.target;
    const viewMap = {
      '+x': { pos: [dist, 0, 0], up: [0, 1, 0] },
      '-x': { pos: [-dist, 0, 0], up: [0, 1, 0] },
      '+y': { pos: [0, 0, dist], up: [0, 1, 0] },
      '-y': { pos: [0, 0, -dist], up: [0, 1, 0] },
      '+z': { pos: [0, dist, 0], up: [0, 0, -1] },
      '-z': { pos: [0, -dist, 0], up: [0, 0, 1] },
      'top':    { pos: [0, dist, 0], up: [0, 0, -1] },
      'bottom': { pos: [0, -dist, 0], up: [0, 0, 1] },
      'front':  { pos: [0, 0, dist], up: [0, 1, 0] },
      'back':   { pos: [0, 0, -dist], up: [0, 1, 0] },
      'left':   { pos: [-dist, 0, 0], up: [0, 1, 0] },
      'right':  { pos: [dist, 0, 0], up: [0, 1, 0] },
      'iso':    { pos: [dist * 0.577, dist * 0.577, dist * 0.577], up: [0, 1, 0] },
    };
    const v = viewMap[view];
    if (!v) { wsSend({ type: 'error', error: `Unknown view: ${view}. Use: +X,-X,+Y,-Y,+Z,-Z,top,bottom,front,back,left,right,iso` }); return; }
    State.activeCamera.position.set(tgt.x + v.pos[0], tgt.y + v.pos[1], tgt.z + v.pos[2]);
    State.activeCamera.up.set(v.up[0], v.up[1], v.up[2]);
    State.orbitControls.update();
    wsSend({ type: 'camera', position: [+(State.activeCamera.position.x * 1000).toFixed(2), +(State.activeCamera.position.z * 1000).toFixed(2), +(State.activeCamera.position.y * 1000).toFixed(2)], target: [+(tgt.x * 1000).toFixed(2), +(tgt.z * 1000).toFixed(2), +(tgt.y * 1000).toFixed(2)] });

  // ── Scene persistence ───────────────────────────────────────

  } else if (cmd === 'getStats') {
    // Frame-time benchmark. Renders off the animation loop and blocks the
    // main thread for frames x frameTime, so it is a deliberate measurement
    // tool, not something to poll.
    //
    // gl.finish() after every frame is the point of the exercise: render()
    // only queues GPU commands, so without it this would time command
    // submission rather than the work. That sync costs a little per frame,
    // which inflates all readings equally and so leaves comparisons honest.
    //
    // Only the WebGL pass is timed — the animation loop also drives labels,
    // the nav cube and IK, which are unaffected by what is being compared.
    const frames = Math.max(1, Math.min(500, Number(data.frames) || 120));
    if (data.transparency !== undefined) {
      const pct = Number(data.transparency);
      if (!isFinite(pct)) { wsSend({ type: 'error', error: 'transparency must be a number' }); return; }
      if (!dev) { wsSend({ type: 'error', error: 'Device not found' }); return; }
      setDeviceOpacity(dev, 1 - pct / 100);
      if (dev === State.activeDevice) syncDeviceOpacitySlider(dev);
    }
    const renderer = State.renderer;
    const gl  = renderer.getContext();
    const cam = State.activeCamera;
    for (let i = 0; i < 10; i++) renderer.render(State.scene, cam);   // warm up
    gl.finish();
    const times = [];
    for (let i = 0; i < frames; i++) {
      const t0 = performance.now();
      renderer.render(State.scene, cam);
      gl.finish();
      times.push(performance.now() - t0);
    }
    const mean = times.reduce((a, b) => a + b, 0) / times.length;
    const sorted = [...times].sort((a, b) => a - b);
    const at = f => sorted[Math.floor(f * (sorted.length - 1))];
    wsSend({
      type: 'stats',
      frames,
      meanFrameMs:   +mean.toFixed(3),
      medianFrameMs: +at(0.5).toFixed(3),
      p95FrameMs:    +at(0.95).toFixed(3),
      minFrameMs:    +sorted[0].toFixed(3),
      fpsFromMean:   +(1000 / mean).toFixed(1),
      canvasPixels:  gl.drawingBufferWidth * gl.drawingBufferHeight,
      canvas:        [gl.drawingBufferWidth, gl.drawingBufferHeight],
      device:        dev ? dev.name : null,
      transparency:  dev ? Math.round((1 - (dev.opacity ?? 1)) * 100) : null,
      drawCalls:     renderer.info.render.calls,
      triangles:     renderer.info.render.triangles,
    });

  } else if (cmd === 'getSceneState') {
    // Return the full scene state (same data as Save Scene, but via WS)
    const stls = State.importedSTLs.map((e, i) => buildObjectInfo(e, i));
    const devices = State.devices.map(d => buildDeviceInfo(d));
    const cam = State.activeCamera;
    const tgt = State.orbitControls.target;
    wsSend({
      type: 'sceneState',
      devices,
      objects: stls,
      camera: {
        position: [+(cam.position.x * 1000).toFixed(2), +(cam.position.z * 1000).toFixed(2), +(cam.position.y * 1000).toFixed(2)],
        target:   [+(tgt.x * 1000).toFixed(2), +(tgt.z * 1000).toFixed(2), +(tgt.y * 1000).toFixed(2)],
      },
      collisionEnabled: State.collisionEnabled,
      labels: State.labelsOn,
      ortho: State.orthoOn,
      floorSize: State.floorSize,
    });

  } else if (cmd === 'captureImage') {
    // Render one frame from a camera given exactly, for machine-vision simulation:
    //   camera: { position, target, up (API frame; mm), fov (vertical deg),
    //             width, height (px), near?, far? (mm) }
    //   clean (default true): draw only the lights, device meshes and imported objects
    //   background: '#rrggbb' (optional), format: 'png' | 'jpeg', quality (jpeg)
    //   exposure: tone-mapping exposure for this render (the view uses 1.4)
    // Returns the image plus K, the OpenCV intrinsic matrix (pixel centres at
    // integer coordinates). Without `camera` it renders the current view.
    const c = data.camera || {};
    const W = Math.max(16, Math.min(4096, Math.round(c.width || 1280)));
    const H = Math.max(16, Math.min(4096, Math.round(c.height || 720)));
    const fov = c.fov || 50;
    const toThree = (v) => new THREE.Vector3(v[0] / 1000, v[2] / 1000, v[1] / 1000);
    let cam;
    if (data.camera) {
      cam = new THREE.PerspectiveCamera(fov, W / H, (c.near || 10) / 1000, (c.far || 20000) / 1000);
      cam.position.copy(toThree(c.position || [800, 0, 600]));
      const up = c.up || [0, 0, 1];
      cam.up.set(up[0], up[2], up[1]).normalize();
      cam.lookAt(toThree(c.target || [0, 0, 0]));
      cam.updateMatrixWorld(true);
    } else {
      cam = State.activeCamera;
    }

    const hidden = [];
    if (data.clean !== false) {
      const keep = new Set();
      State.devices.forEach(d => d.rootGroup && keep.add(d.rootGroup));
      State.importedSTLs.forEach(e => e.mesh && keep.add(e.mesh));
      for (const obj of State.scene.children) {
        if (obj.visible && !obj.isLight && !keep.has(obj)) { obj.visible = false; hidden.push(obj); }
      }
      State.scene.traverse((obj) => {
        // helper axes, EE orientation lines, chain lines and labels
        if (obj.visible && (obj.isLine || obj.isCSS2DObject)) { obj.visible = false; hidden.push(obj); }
      });
    }
    const oldBg = State.scene.background;
    if (data.background) State.scene.background = new THREE.Color(data.background);

    const r = State.renderer;
    const oldSize = r.getSize(new THREE.Vector2());
    const oldRatio = r.getPixelRatio();
    const oldExposure = r.toneMappingExposure;
    if (typeof data.exposure === 'number') r.toneMappingExposure = data.exposure;
    let url;
    try {
      r.setPixelRatio(1);
      r.setSize(W, H, false);
      r.render(State.scene, cam);
      const out = document.createElement('canvas');
      out.width = W; out.height = H;
      out.getContext('2d').drawImage(r.domElement, 0, 0);
      const fmt = data.format === 'jpeg' ? 'image/jpeg' : 'image/png';
      url = out.toDataURL(fmt, data.quality || 0.92);
    } finally {
      r.setPixelRatio(oldRatio);
      r.setSize(oldSize.x, oldSize.y, false);
      r.toneMappingExposure = oldExposure;
      hidden.forEach(o => { o.visible = true; });
      State.scene.background = oldBg;
      State.requestRender();
    }
    const fy = (H / 2) / Math.tan(fov * Math.PI / 360);
    wsSend({
      type: 'image',
      format: data.format === 'jpeg' ? 'jpeg' : 'png',
      width: W, height: H,
      K: [[fy, 0, W / 2 - 0.5], [0, fy, H / 2 - 0.5], [0, 0, 1]],
      data: url.split(',')[1],
      _reqId: data._reqId,
    });

  } else if (cmd === 'saveScene') {
    // Trigger browser download of scene JSON file
    exportSceneState();
    wsSend({ type: 'sceneSaved' });

  // ── Help / command listing ──────────────────────────────────

  } else if (cmd === 'help' || cmd === 'listCommands') {
    wsSend({ type: 'help', commands: COMMANDS });

  // ── Real robot bridge ─────────────────────────────────────────

  } else if (cmd === 'bridgeStatus') {
    updateBridgeStatus(data);

  } else if (cmd !== undefined) {
    wsSend({ type: 'error', error: `Unknown command: ${cmd}` });
  }
}

// ============================================================
// Bridge status handling
// ============================================================
let _bridgeVisible = false;

let _lastBridge = null, _lastBridgeT = 0;

// What the robot is doing. Whether there is one at all comes first: without
// a robot, "motion off" would read as if one stood there waiting.
function _bridgeStateText(d) {
  if (!d.robotConnected) {
    return d.robotConnecting ? `NOT CONNECTED — trying ${d.robotIp || 'the robot'}…`
         : d.robotLost ? 'CONNECTION LOST — press Connect when the robot is back'
         : 'NOT CONNECTED';
  }
  if (d.robotHomed === false) return 'ACTIVATING AND HOMING';
  const s = d.paused ? 'E-STOPPED' : d.collisionStopped ? 'COLLISION STOP' : d.enabled ? 'ACTIVE' : 'IDLE';
  return s + (d.atTarget ? ' (at target)' : '');
}

function updateBridgeStatus(data) {
  _lastBridge = { connected: !!data.robotConnected, enabled: !!data.enabled, paused: !!data.paused,
                  collisionStopped: !!data.collisionStopped, atTarget: !!data.atTarget,
                  realJoints: data.realJoints || [], sim: !!data.sim };
  _lastBridgeT = performance.now();
  const statusEl  = document.getElementById('robot-status');
  const dotEl     = document.getElementById('robot-dot');
  const textEl    = document.getElementById('robot-text');
  const panelEl   = document.getElementById('bridge-panel');
  const infoEl    = document.getElementById('bridge-info');

  if (!statusEl) return;

  statusEl.style.display = '';
  if (!_bridgeVisible && panelEl) {
    panelEl.style.display = '';
    _bridgeVisible = true;
    _initBridgePanel();
    // The control panel is routinely taller than the viewport, and the robot
    // sections are appended at the very bottom of it — so they arrive
    // off-screen. Scroll them in once, when the bridge connects.
    panelEl.scrollIntoView({ block: 'nearest' });
  }

  const sim     = data.sim ? ' (sim)' : '';
  const enabled = data.enabled;
  const paused  = data.paused;
  const collisionStopped = data.collisionStopped;

  if (!data.robotConnected) {
    dotEl.className = data.robotLost ? 'dot err' : 'dot off';
    textEl.textContent = data.robotConnecting ? 'Robot: connecting…' : data.robotLost ? 'Robot: connection lost' : 'Robot: disconnected';
  } else if (paused) {
    dotEl.className = 'dot err';
    textEl.textContent = `Robot: E-STOP${sim}`;
  } else if (collisionStopped) {
    dotEl.className = 'dot err';
    textEl.textContent = `Robot: COLLISION${sim}`;
  } else if (enabled) {
    dotEl.className = 'dot active';
    textEl.textContent = `Robot: active${sim}`;
  } else {
    dotEl.className = 'dot on';
    textEl.textContent = `Robot: connected${sim}`;
  }

  State.setBridgeActive(data.robotConnected && !paused);
  State.setBridgeEnabled(!!enabled && !paused && !collisionStopped);
  State.setBridgeAtTarget(!!data.atTarget);
  updateGripperStatus(data.gripper);

  if (infoEl) {
    infoEl.textContent = _bridgeStateText(data) + (data.robotConnected ? ` — vel: ${Math.round(data.velScale * 100)}%` : '');
  }

  const velSlider = document.getElementById('bridgeVelScale');
  const velVal    = document.getElementById('bridgeVelVal');
  if (velSlider && !velSlider._userInteracting) {
    velSlider.value = Math.round(data.velScale * 100);
  }
  if (velVal) velVal.textContent = `${Math.round(data.velScale * 100)}%`;

  // Show the bridge's robot IP unless the user is typing a new one.
  const ipInput = document.getElementById('bridgeRobotIp');
  if (ipInput && data.robotIp && document.activeElement !== ipInput) {
    ipInput.value = data.robotIp;
  }
  _bridgeLink = {
    ip: data.robotIp || '',
    connected: !!data.robotConnected,
    connecting: !!data.robotConnecting,
  };
  _updateConnectBtn();
}

// Last robot-link state the bridge reported, for the Connect button.
let _bridgeLink = { ip: '', connected: false, connecting: false };

// Connect / Disconnect / Cancel, depending on the link and on whether the
// IP field still names the robot the bridge is linked to.
function _connectBtnAction() {
  const ipInput = document.getElementById('bridgeRobotIp');
  const typed   = ipInput ? ipInput.value.trim() : _bridgeLink.ip;
  const linked  = _bridgeLink.connected || _bridgeLink.connecting;
  if (linked && (typed === _bridgeLink.ip || !typed)) {
    return _bridgeLink.connected ? 'disconnect' : 'cancel';
  }
  return 'connect';
}

function _updateConnectBtn() {
  const btn = document.getElementById('bridgeRobotIpBtn');
  if (!btn) return;
  const action = _connectBtnAction();
  btn.textContent = { connect: 'Connect', disconnect: 'Disconnect', cancel: 'Cancel' }[action];
  btn.title = {
    connect:    'Connect to the robot at this IP address',
    disconnect: 'Stop the robot and drop the connection',
    cancel:     'Stop trying to connect',
  }[action];
}

export function sendBridgeCommand(cmd, params) {
  wsSend({ type: 'bridgeCommand', cmd, ...params });
}

// ============================================================
// Gripper
// ============================================================

// Normalised 0-1 opening last sent, so the analogue VR trigger only emits a
// command when it has actually moved. The bridge throttles as well, but there
// is no point putting 50 messages a second on the socket.
let _gripperSent = -1;
const GRIPPER_SEND_EPS = 0.02;

/**
 * Drive the gripper from a normalised opening: 0 = fully closed, 1 = fully
 * open. Used by the panel slider and the VR trigger.
 */
export function setGripperOpening(fraction, immediate = false) {
  const f = Math.max(0, Math.min(1, fraction));
  if (!immediate && Math.abs(f - _gripperSent) < GRIPPER_SEND_EPS) return;
  _gripperSent = f;
  sendBridgeCommand('setGripper', { opening: f, immediate });
}

function updateGripperStatus(g) {
  const section = document.getElementById('gripper-section');
  if (!section) return;

  State.setGripperState(g || null);

  if (!g || !g.present) {
    section.style.display = 'none';
    return;
  }
  // Same again for the gripper controls, which sit below the bridge panel.
  const wasHidden = section.style.display === 'none';
  section.style.display = '';
  if (wasHidden) section.scrollIntoView({ block: 'nearest' });

  const infoEl = document.getElementById('gripper-info');
  if (infoEl) {
    const bits = [g.tool || 'gripper', `${g.pos.toFixed(2)} mm`];
    if (g.holding) bits.push('holding part');
    if (!g.homed)  bits.push('not homed');
    if (g.error)   bits.push('ERROR');
    infoEl.textContent = bits.join(' — ');
    infoEl.style.color = g.error ? '#f88' : g.holding ? '#8e8' : '#889';
  }

  const span = Math.max(1e-6, g.max - g.min);
  const slider = document.getElementById('gripperOpening');
  const val    = document.getElementById('gripperOpeningVal');
  if (slider && !slider._userInteracting) {
    slider.value = Math.round(((g.pos - g.min) / span) * 100);
  }
  if (val) val.textContent = `${g.pos.toFixed(2)} mm`;

  const forceSlider = document.getElementById('gripperForce');
  const forceVal    = document.getElementById('gripperForceVal');
  if (forceSlider && !forceSlider._userInteracting) forceSlider.value = g.force;
  if (forceVal) forceVal.textContent = `${g.force}%`;

  const velSlider = document.getElementById('gripperVel');
  const velVal    = document.getElementById('gripperVelVal');
  if (velSlider && !velSlider._userInteracting) velSlider.value = g.vel;
  if (velVal) velVal.textContent = `${g.vel}%`;
}

// Track pointer state so incoming status does not fight the user's drag
function _bindSliderGrab(el) {
  if (!el) return;
  el._userInteracting = false;
  el.addEventListener('pointerdown', () => { el._userInteracting = true; });
  el.addEventListener('pointerup',   () => { el._userInteracting = false; });
  el.addEventListener('pointercancel', () => { el._userInteracting = false; });
}

function _initGripperPanel() {
  const openBtn  = document.getElementById('gripperOpenBtn');
  const closeBtn = document.getElementById('gripperCloseBtn');
  // Keep _gripperSent in step with what the buttons commanded, otherwise a
  // later slider drag back to that same value would be suppressed as a repeat.
  if (openBtn)  openBtn.addEventListener('click',  () => { _gripperSent = 1; sendBridgeCommand('gripperOpen'); });
  if (closeBtn) closeBtn.addEventListener('click', () => { _gripperSent = 0; sendBridgeCommand('gripperClose'); });

  const opening    = document.getElementById('gripperOpening');
  const openingVal = document.getElementById('gripperOpeningVal');
  _bindSliderGrab(opening);
  if (opening) {
    opening.addEventListener('input', () => {
      const f = parseInt(opening.value) / 100;
      const g = State.gripperState;
      if (openingVal && g) {
        openingVal.textContent = `${(g.min + f * (g.max - g.min)).toFixed(2)} mm`;
      }
      setGripperOpening(f);
    });
  }

  const force    = document.getElementById('gripperForce');
  const forceVal = document.getElementById('gripperForceVal');
  _bindSliderGrab(force);
  if (force) {
    force.addEventListener('input', () => {
      const pct = parseInt(force.value);
      if (forceVal) forceVal.textContent = `${pct}%`;
      sendBridgeCommand('setGripperForce', { force: pct });
    });
  }

  const gvel    = document.getElementById('gripperVel');
  const gvelVal = document.getElementById('gripperVelVal');
  _bindSliderGrab(gvel);
  if (gvel) {
    gvel.addEventListener('input', () => {
      const pct = parseInt(gvel.value);
      if (gvelVal) gvelVal.textContent = `${pct}%`;
      sendBridgeCommand('setGripperVel', { vel: pct });
    });
  }
}

function _initBridgePanel() {
  const enableBtn  = document.getElementById('bridgeEnableBtn');
  const disableBtn = document.getElementById('bridgeDisableBtn');
  const estopBtn   = document.getElementById('bridgeEstopBtn');
  const resetBtn   = document.getElementById('bridgeResetBtn');
  const velSlider  = document.getElementById('bridgeVelScale');
  const velVal     = document.getElementById('bridgeVelVal');

  if (enableBtn)  enableBtn.addEventListener('click',  () => sendBridgeCommand('enable'));
  if (disableBtn) disableBtn.addEventListener('click', () => sendBridgeCommand('disable'));
  if (estopBtn)   estopBtn.addEventListener('click',   () => sendBridgeCommand('estop'));
  if (resetBtn)   resetBtn.addEventListener('click',   () => sendBridgeCommand('reset'));

  const clearQBtn = document.getElementById('bridgeClearQueueBtn');
  if (clearQBtn) clearQBtn.addEventListener('click', async () => {
    // A running macro would just queue the next move straight back up.
    // Loaded lazily: macro.js imports this module.
    try {
      const macro = await import('./macro.js');
      if (macro.isMacroRunning()) macro.stopMacro();
    } catch (e) {
      console.warn('[Bridge] could not stop the macro:', e);
    }
    sendBridgeCommand('clearQueue');
  });

  const ipInput = document.getElementById('bridgeRobotIp');
  const ipBtn   = document.getElementById('bridgeRobotIpBtn');
  const ipRe    = /^(25[0-5]|2[0-4]\d|1?\d?\d)(\.(25[0-5]|2[0-4]\d|1?\d?\d)){3}$/;
  const sendIp  = () => {
    if (_connectBtnAction() !== 'connect') {
      sendBridgeCommand('disconnectRobot');
      return;
    }
    const ip = ipInput.value.trim();
    if (!ipRe.test(ip)) {
      ipInput.style.borderColor = '#c44';
      return;
    }
    ipInput.style.borderColor = '';
    sendBridgeCommand('setRobotIp', { ip });
    ipInput.blur();
  };
  if (ipInput && ipBtn) {
    ipBtn.addEventListener('click', sendIp);
    ipInput.addEventListener('keydown', (e) => {
      e.stopPropagation();   // keep typing out of the viewer's key shortcuts
      if (e.key === 'Enter' && _connectBtnAction() === 'connect') sendIp();
    });
    ipInput.addEventListener('input', () => {
      ipInput.style.borderColor = '';
      _updateConnectBtn();
    });
  }

  if (velSlider) {
    velSlider._userInteracting = false;
    velSlider.addEventListener('pointerdown', () => { velSlider._userInteracting = true; });
    velSlider.addEventListener('pointerup',   () => { velSlider._userInteracting = false; });
    velSlider.addEventListener('input', () => {
      const pct = parseInt(velSlider.value);
      if (velVal) velVal.textContent = `${pct}%`;
      sendBridgeCommand('setVelScale', { scale: pct / 100 });
    });
  }

  _initGripperPanel();
}

// ============================================================
// Callback injection for setActiveDevice (avoids circular import)
// ============================================================
let _setActiveDeviceFn = () => {};
export function registerSetActiveDevice(fn) { _setActiveDeviceFn = fn; }

// ============================================================
// Available configs (registered by main.js)
// ============================================================
let _availableConfigs = [];
export function registerAvailableConfigs(configs) { _availableConfigs = configs; }

// ============================================================
// wsConnect
// ============================================================
export function wsConnect() {
  if (location.protocol === 'file:') return;

  const proto = location.protocol === 'https:' ? 'wss:' : 'ws:';
  const url   = `${proto}//${location.host}/ws?role=viewer&session=${getSessionId()}`;

  const socket = new WebSocket(url);
  State.setWs(socket);

  socket.onopen = () => {
    wsSetStatus('on');
    console.log('WebSocket connected');
  };

  socket.onmessage = (event) => {
    try {
      const data = JSON.parse(event.data);
      handleCommand(data);
      State.requestRender();   // commands move robots / add devices off the input path
    } catch (e) {
      console.warn('WS bad message:', e);
    }
  };

  socket.onclose = () => {
    wsSetStatus('off');
    State.setWs(null);
    State.setWsReconnectTimer(setTimeout(wsConnect, 2000));
  };

  socket.onerror = () => {
    wsSetStatus('err');
  };
}
