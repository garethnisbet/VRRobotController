// ============================================================
// js/state.js — all shared mutable globals
// ============================================================
// All values start as undefined/null and are initialised by
// scene.js (for Three.js objects) or by direct assignment from
// other modules via the setter helpers below.

// Three.js core
export let scene         = null;
export let camera        = null;
export let renderer      = null;
export let labelRenderer = null;

// Cameras
export let orthoCamera  = null;
export let activeCamera = null;
export let orthoOn      = false;

// Splat foreground clip (0 = off, 1 = clip everything up to ~2x orbit
// distance). Applied in both perspective and orthographic views.
export let splatClipFraction = 0;

// Point cloud foreground clip, same semantics as splatClipFraction.
export let pointCloudClipFraction = 0;

// Controls
export let orbitControls           = null;
export let transformControls       = null;
export let stlTransformControls    = null;
export let deviceTransformControls = null;
// Visibility-box gizmo — created lazily by visbox.js the first time a
// box is placed, registered here so setOrtho can retarget its camera.
export let visBoxControls          = null;

// Multi-device registry
export const devices = [];
export let activeDevice    = null;
export let deviceIdCounter = 0;

// UI flags
export let labelsOn         = false;
export let originsOn        = false;
export let moveDeviceActive = false;

// Joint/pose limits. When off, sliders open up to a free range and the
// clamping in kinematics.js / hexapod.js is skipped.
export let limitsEnabled = true;

// Floor
export let floorSize = 2;

// Collision
export let collisionEnabled      = false;
export let floorCollisionEnabled = true;
export let lastCollisions        = [];

// STL import
export const importedSTLs = [];
export let stlColorIdx    = 0;

// STL selection
export let selectedSTL      = null;
export let selectedListItem = null;
export let lockAspect       = false;
export let stlSelectable    = true;

// WebSocket
export let ws               = null;
export let wsReconnectTimer = null;

// ============================================================
// Setters — used when a let-export must be reassigned from
// another module (ES modules cannot reassign a foreign binding)
// ============================================================

export function initCoreObjects(s, c, r, lr) {
  scene = s; camera = c; renderer = r; labelRenderer = lr;
}

export function initCameras(ortho, active) {
  orthoCamera = ortho; activeCamera = active;
}

export function initControls(orbit, transform, stlTransform, deviceTransform) {
  orbitControls          = orbit;
  transformControls      = transform;
  stlTransformControls   = stlTransform;
  deviceTransformControls = deviceTransform;
}

export function setActiveCamera(cam)  { activeCamera = cam; }
export function setVisBoxControls(g)  { visBoxControls = g; }
export function setOrthoOn(v)         { orthoOn = v; }
export function setSplatClipFraction(v) { splatClipFraction = v; }
export function setPointCloudClipFraction(v) { pointCloudClipFraction = v; }

export function setActiveDevice(dev)  { activeDevice = dev; }
export function incrementDeviceId()   { return 'dev_' + (deviceIdCounter++); }
export function resetDeviceIdCounter() { deviceIdCounter = 0; }

export function setLabelsOn(v)          { labelsOn = v; }
export function setOriginsOn(v)         { originsOn = v; }
export function setMoveDeviceActive(v)  { moveDeviceActive = v; }
export function setLimitsEnabled(v)     { limitsEnabled = v; }

export function setFloorSize(v)         { floorSize = v; }

export function setCollisionEnabled(v)       { collisionEnabled = v; }
export function setFloorCollisionEnabled(v)  { floorCollisionEnabled = v; }
export function setLastCollisions(arr)       { lastCollisions = arr; }

export function setStlColorIdx(v)       { stlColorIdx = v; }
export function setSelectedSTL(e)       { selectedSTL = e; }
export function setSelectedListItem(i)  { selectedListItem = i; }
export function setLockAspect(v)        { lockAspect = v; }
export function setStlSelectable(v)     { stlSelectable = v; }

export function setWs(socket)           { ws = socket; }
export function setWsReconnectTimer(t)  { wsReconnectTimer = t; }

// VR
export let vrActive       = false;
export let vrRig          = null;
export let passthroughOn  = false;

export function setVRActive(v)       { vrActive = v; }
export function setVRRig(rig)        { vrRig = rig; }
export function setPassthroughOn(v)  { passthroughOn = v; }

// Real robot bridge
export let bridgeActive = false;
export function setBridgeActive(v) { bridgeActive = v; }

// True while teleoperation is enabled, so VR only drives the gripper when
// the operator has explicitly armed the bridge.
export let bridgeEnabled = false;
export function setBridgeEnabled(v) { bridgeEnabled = v; }

// True while the real robot's joints have caught up with the pose the bridge
// last received. The macro runner clears it when it issues a move and waits for
// the bridge to raise it again, so a step is not counted as done until the
// hardware has actually arrived.
export let bridgeAtTarget = false;
export function setBridgeAtTarget(v) { bridgeAtTarget = v; }

// Latest gripper state from the bridge: { present, min, max, pos, holding, ... }
export let gripperState = null;
export function setGripperState(v) { gripperState = v; }

// ============================================================
// On-demand rendering
// ------------------------------------------------------------
// The animation loop only draws a frame when something has
// changed. `requestRender()` flags that the next loop iteration
// must render. For things that animate continuously (e.g. a
// Gaussian-splat viewer that re-sorts every frame) register a
// key with setContinuousRender(key, true) to keep drawing until
// it is released. VR always renders (driven by WebXR).
// ============================================================
export let needsRender = true;
export function requestRender() { needsRender = true; }
export function clearNeedsRender() { needsRender = false; }

const _continuousKeys = new Set();
export function setContinuousRender(key, on) {
  if (on) _continuousKeys.add(key); else _continuousKeys.delete(key);
  if (on) needsRender = true;
}
export function shouldRenderContinuously() { return _continuousKeys.size > 0; }
