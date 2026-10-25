// ============================================================
// js/macro.js — record and replay sequences of viewer commands
// ============================================================
// A macro is plain text, one command per line, using the same verbs the
// WebSocket API exposes (see COMMANDS in websocket.js):
//
//   # comment
//   setJoints angles=[0, 20, -10, 0, -10, 0]
//   moveTo position=[250, 0, 150] orientation=[0, 90, 0]
//   wait 1.5
//   gripper close
//   {"cmd": "setObject", "name": "part", "position": [0, 0, 50]}
//
// Arguments are `key=value` with JSON values, so anything the API accepts can
// be written directly; a line starting with `{` is passed through as raw JSON
// for the rare command that is easier to write that way.
//
// `wait` and `gripper` are handled by the runner rather than the API: the
// first paces the sequence, the second talks to the real-robot bridge.
//
// In the editor, Ctrl+Enter runs the highlighted lines (or the cursor's line)
// and Ctrl+/ comments them out or back in.
// ============================================================
import * as State from './state.js';
import {
  handleCommand, buildState, wsSend, setReplySink, sendBridgeCommand, COMMANDS,
} from './websocket.js';
import { getEEWorldPosition } from './kinematics.js';
import { dbSave, dbLoad } from './storage.js';

const MACROS_KEY = 'macros';
const DRAFT_KEY  = 'macro_draft';

// Runner verbs — handled here, not dispatched to the API.
const LOCAL_VERBS = { wait: 1, gripper: 1 };

// Commands that start a motion the runner should wait out before stepping on.
const MOTION_VERBS = new Set([
  'setJoints', 'setSingleJoint', 'home', 'demoPose', 'moveTo', 'setIKTarget',
  'setPlatformPose', 'setLegLengths', 'setVirtualAngles',
]);

const IK_TOLERANCE_M  = 0.001;    // 1 mm — close enough to call the pose reached
const IK_SETTLE_MS    = 4000;     // give up waiting on an unreachable target
const BRIDGE_WAIT_MS  = 30000;    // the real robot can be a long way from the pose
const GRIPPER_WAIT_MS = 5000;     // jaws are slow, but not this slow
const POLL_MS         = 50;

// ============================================================
// Parsing
// ============================================================

// Split on whitespace, but keep bracketed values and quoted strings whole so
// `angles=[0, 20, -10]` survives as one token.
function tokenize(line) {
  const out = [];
  let cur = '', depth = 0, quote = null;
  for (const ch of line) {
    if (quote) {
      cur += ch;
      if (ch === quote) quote = null;
      continue;
    }
    if (ch === '"' || ch === "'") { quote = ch; cur += ch; continue; }
    if (ch === '[' || ch === '{') depth++;
    else if (ch === ']' || ch === '}') depth--;
    if (depth === 0 && /\s/.test(ch)) {
      if (cur) { out.push(cur); cur = ''; }
      continue;
    }
    cur += ch;
  }
  if (depth !== 0) throw new Error('unbalanced brackets');
  if (quote)      throw new Error('unterminated string');
  if (cur) out.push(cur);
  return out;
}

// JSON where it parses, bare text otherwise — so `close` stays the string
// "close" while `1.5` and `[1, 2, 3]` come back typed.
function parseValue(s) {
  try { return JSON.parse(s); } catch { return s; }
}

function parseLine(line) {
  if (line[0] === '{') {
    const data = JSON.parse(line);
    if (!data.cmd) throw new Error('JSON command needs a "cmd" field');
    return { verb: data.cmd, data, args: [] };
  }

  const tokens = tokenize(line);
  const verb   = tokens.shift();
  const data   = { cmd: verb };
  const args   = [];

  for (const tok of tokens) {
    const eq = tok.indexOf('=');
    if (eq > 0 && /^[A-Za-z_]\w*$/.test(tok.slice(0, eq))) {
      data[tok.slice(0, eq)] = parseValue(tok.slice(eq + 1));
    } else {
      args.push(parseValue(tok));
    }
  }

  if (!LOCAL_VERBS[verb] && !COMMANDS[verb]) {
    throw new Error(`unknown command "${verb}"`);
  }
  return { verb, data, args };
}

/**
 * Parse macro text into runnable steps. Blank lines and `#` / `//` comments are
 * dropped. Every line is checked up front so a typo halfway down a sequence is
 * reported before the first one runs.
 */
export function parseMacro(text, firstLine = 1) {
  const steps = [], errors = [];
  text.split('\n').forEach((raw, i) => {
    const line = raw.trim();
    const n = i + firstLine;
    if (!line || line.startsWith('#') || line.startsWith('//')) return;
    try {
      steps.push({ line: n, src: line, ...parseLine(line) });
    } catch (e) {
      errors.push(`line ${n}: ${e.message}`);
    }
  });
  return { steps, errors };
}

// ============================================================
// Recording — turn the current pose into a macro line
// ============================================================
const fmt = (n) => +Number(n).toFixed(3);

/** `setJoints` line for the active device's current joint angles. */
export function recordJointsLine() {
  const dev = State.activeDevice;
  if (!dev) return null;
  const st = buildState(dev);
  if (st.deviceType === 'hexapod') {
    return `setPlatformPose pose=[${st.platformPose.map(fmt).join(', ')}]`;
  }
  if (!st.joints) return null;
  return `setJoints angles=[${st.joints.map(fmt).join(', ')}]`;
}

/** `moveTo` line for the active device's current end-effector pose. */
export function recordPoseLine() {
  const dev = State.activeDevice;
  if (!dev) return null;
  const st = buildState(dev);
  if (st.deviceType === 'hexapod') {
    return `setPlatformPose pose=[${st.platformPose.map(fmt).join(', ')}]`;
  }
  if (!st.eePosition) return null;
  return `moveTo position=[${st.eePosition.map(fmt).join(', ')}] ` +
         `orientation=[${st.eeOrientation.map(fmt).join(', ')}]`;
}

/**
 * `gripper` line for the real gripper's current opening. A gripper holding a
 * part records as `close`, so replaying it grips again rather than stopping
 * at the part's width.
 */
export function recordGripperLine() {
  const g = State.gripperState;
  if (!g || !g.present) return null;
  if (g.holding) return 'gripper close';
  const frac = (g.pos - g.min) / Math.max(1e-6, g.max - g.min);
  if (frac >= 0.98) return 'gripper open';
  if (frac <= 0.02) return 'gripper close';
  return `gripper ${frac.toFixed(2)}`;
}

// ============================================================
// Running
// ============================================================
let _running     = false;
let _abort       = false;   // stop the run, for any reason
let _userStopped = false;   // ...specifically because Stop was pressed
let _loop        = false;
let _stepDelay   = 500;

export function isMacroRunning() { return _running; }

const sleep = (ms) => new Promise(r => setTimeout(r, ms));

/** Poll `test` until it passes or `timeoutMs` elapses. Aborts with the run. */
async function waitUntil(test, timeoutMs) {
  const deadline = performance.now() + timeoutMs;
  while (performance.now() < deadline) {
    if (_abort) return false;
    if (test()) return true;
    await sleep(POLL_MS);
  }
  return false;
}

// The viewer's IK runs in the animation loop, so a target set this frame is
// only reached some frames later. Converged means either inside tolerance or
// the end-effector has stopped moving (an unreachable target settles short).
function makeIKSettleTest(dev) {
  let lastErr = Infinity, stalled = 0;
  return () => {
    State.scene.updateMatrixWorld(true);
    const err = getEEWorldPosition(dev).distanceTo(dev.ikTarget.position);
    if (err < IK_TOLERANCE_M) return true;
    stalled = Math.abs(err - lastErr) < 1e-6 ? stalled + 1 : 0;
    lastErr = err;
    return stalled >= 4;
  };
}

/**
 * Dispatch one API command, collecting any error it reports. Commands answer
 * over the socket, so the sink is installed just for this call.
 */
function dispatch(data) {
  let error = null;
  setReplySink((reply) => { if (reply && reply.type === 'error') error = reply.error; });
  try {
    handleCommand(data);
  } finally {
    setReplySink(null);
  }
  State.requestRender();
  return error;
}

async function runLocalVerb(step) {
  if (step.verb === 'wait') {
    const secs = Number(step.data.seconds ?? step.args[0] ?? 1);
    if (!isFinite(secs) || secs < 0) return `bad wait time "${step.args[0]}"`;
    const deadline = performance.now() + secs * 1000;
    await waitUntil(() => performance.now() >= deadline, secs * 1000 + POLL_MS);
    return null;
  }

  // gripper open | close | <0..1>
  const arg = step.data.opening ?? step.args[0];
  if (arg === 'open') {
    sendBridgeCommand('gripperOpen');
  } else if (arg === 'close') {
    sendBridgeCommand('gripperClose');
  } else {
    const f = Number(arg);
    if (!isFinite(f) || f < 0 || f > 1) return `gripper takes open, close, or 0..1 (got "${arg}")`;
    sendBridgeCommand('setGripper', { opening: f, immediate: true });
  }
  await waitForGripper();
  return null;
}

// The bridge reports jaw position at 10 Hz. The move is done once that stops
// changing, or once the jaws report a grip on something.
async function waitForGripper() {
  if (!State.gripperState?.present) return;
  let last = null, still = 0;
  await sleep(200);   // let the first status carrying the new target arrive
  await waitUntil(() => {
    const g = State.gripperState;
    if (!g) return true;
    if (g.holding) return true;
    still = (last !== null && Math.abs(g.pos - last) < 0.05) ? still + 1 : 0;
    last = g.pos;
    return still >= 4;
  }, GRIPPER_WAIT_MS);
}

/**
 * Wait out the motion a step started, in the viewer and on the real robot.
 * Returns a warning for a step that timed out; a slow or unreachable pose is
 * worth flagging but not worth abandoning the rest of the sequence over.
 */
async function settle(step) {
  const dev = State.activeDevice;
  if (!dev || !MOTION_VERBS.has(step.verb)) return null;

  if (dev.ikMode && dev.type !== 'hexapod') {
    const settled = await waitUntil(makeIKSettleTest(dev), IK_SETTLE_MS);
    if (_abort) return null;
    // Settling short of the target is the quiet failure that matters: the
    // sequence carries on from a pose that is not the one that was recorded.
    State.scene.updateMatrixWorld(true);
    const offMm = getEEWorldPosition(dev).distanceTo(dev.ikTarget.position) * 1000;
    if (!settled) {
      return `line ${step.line}: IK still moving after ${IK_SETTLE_MS / 1000}s (${offMm.toFixed(1)} mm off)`;
    }
    if (offMm > IK_TOLERANCE_M * 1000) {
      return `line ${step.line}: stopped ${offMm.toFixed(1)} mm short — target may be out of reach`;
    }
  }
  if (_abort) return null;

  if (State.bridgeEnabled) {
    // Push the settled pose so the bridge is aiming at where we ended up
    // rather than the pose from its last 2 Hz poll, then wait for the arm.
    State.setBridgeAtTarget(false);
    wsSend(buildState(dev));
    if (!await waitUntil(() => State.bridgeAtTarget, BRIDGE_WAIT_MS) && !_abort) {
      return `line ${step.line}: robot did not reach the pose in time`;
    }
  }
  return null;
}

/**
 * Run macro text. `report(message, cls)` receives progress; `onFinish()` fires
 * once the run stops for any reason. `firstLine` is the editor line `text`
 * starts on, so a partial run still reports the right line numbers.
 */
export async function runMacro(text, report, onFinish, firstLine = 1) {
  if (_running) return;

  const { steps, errors } = parseMacro(text, firstLine);
  if (errors.length) { report(errors.join('\n'), 'error'); onFinish(); return; }
  if (!steps.length) { report('Nothing to run', 'error'); onFinish(); return; }

  _running     = true;
  _abort       = false;
  _userStopped = false;
  let pass = 0;
  const warnings = [];

  try {
    do {
      pass++;
      for (let i = 0; i < steps.length && !_abort; i++) {
        const step = steps[i];
        const lap  = _loop ? ` (pass ${pass})` : '';
        report(`Step ${i + 1}/${steps.length}${lap}: ${step.src}`, 'running');

        const err = LOCAL_VERBS[step.verb]
          ? await runLocalVerb(step)
          : dispatch(step.data);

        // A command that failed leaves the robot somewhere the rest of the
        // sequence does not expect, so stop rather than plough on.
        if (err) { report(`line ${step.line}: ${err}`, 'error'); _abort = true; break; }

        const warning = await settle(step);
        if (warning) warnings.push(warning);
        if (!_abort && _stepDelay > 0) await sleep(_stepDelay);
      }
    } while (_loop && !_abort);

    if (_userStopped) {
      report('Stopped', 'error');
    } else if (!_abort) {
      const n = `${steps.length} step${steps.length === 1 ? '' : 's'}`;
      if (warnings.length) report(`Finished ${n} with warnings:\n${warnings.join('\n')}`, 'error');
      else                 report(`Finished — ${n}`, 'done');
    }
    // An aborting error already reported itself — leave that message up.
  } catch (e) {
    report(`Failed: ${e.message}`, 'error');
    console.error('[Macro]', e);
  } finally {
    _running = false;
    onFinish();
  }
}

export function stopMacro() { _userStopped = true; _abort = true; }

// ============================================================
// Saved macros (IndexedDB)
// ============================================================
let _saved = {};   // name -> text

async function loadSaved() {
  try {
    const rec = await dbLoad(MACROS_KEY);
    if (rec && typeof rec === 'object') _saved = rec;
  } catch (e) {
    console.warn('[Macro] could not read saved macros:', e);
  }
  return _saved;
}

async function persist() {
  try {
    await dbSave({ ..._saved }, MACROS_KEY);
  } catch (e) {
    console.warn('[Macro] could not save macros:', e);
  }
}

async function persistDraft(text) {
  try {
    await dbSave({ text }, DRAFT_KEY);
  } catch (e) {
    console.warn('[Macro] could not save the draft:', e);
  }
}

async function loadDraft() {
  try {
    const rec = await dbLoad(DRAFT_KEY);
    return rec && typeof rec.text === 'string' ? rec.text : '';
  } catch (e) {
    console.warn('[Macro] could not read the draft:', e);
    return '';
  }
}

// ============================================================
// Window placement — drag, resize, open/collapsed state
// ============================================================
// Kept in localStorage rather than the scene record: where someone likes their
// macro window is a property of the screen they are sitting at, not of the
// scene, and it has to be readable synchronously so the window does not appear
// in the wrong place for a frame.
const WINDOW_KEY = 'robotvis_macro_window';
const TITLEBAR_MARGIN = 32;   // keep this much of the title bar reachable

function loadWindowState() {
  try {
    return JSON.parse(localStorage.getItem(WINDOW_KEY)) || {};
  } catch {
    return {};
  }
}

function saveWindowState(win) {
  const prev = loadWindowState();
  // A hidden element measures zero, and a collapsed one has no height worth
  // keeping — carry the last real geometry forward in both cases.
  const live = !win.hidden;
  const state = {
    ...prev,
    open: live,
    collapsed: win.classList.contains('collapsed'),
  };
  if (live) {
    state.left  = win.offsetLeft;
    state.top   = win.offsetTop;
    state.width = win.style.width || prev.width || null;
    if (!state.collapsed) state.height = win.style.height || prev.height || null;
  }
  try {
    localStorage.setItem(WINDOW_KEY, JSON.stringify(state));
  } catch (e) {
    console.warn('[Macro] could not save the window position:', e);
  }
}

/** Keep enough of the window on screen that its title bar can still be grabbed. */
function clampIntoView(win) {
  const maxLeft = window.innerWidth  - TITLEBAR_MARGIN;
  const maxTop  = window.innerHeight - TITLEBAR_MARGIN;
  win.style.left = `${Math.max(TITLEBAR_MARGIN - win.offsetWidth, Math.min(win.offsetLeft, maxLeft))}px`;
  win.style.top  = `${Math.max(0, Math.min(win.offsetTop, maxTop))}px`;
}

function initWindowChrome(win, onChange) {
  const bar = document.getElementById('macro-titlebar');

  // ── Drag by the title bar ────────────────────────────────
  // Moves and the release are tracked on the window, not the title bar: the
  // pointer routinely runs ahead of the bar during a fast drag, and the
  // listeners are only attached while a drag is actually in progress.
  let grabX = 0, grabY = 0, dragging = false;

  const onMove = (e) => {
    win.style.left = `${e.clientX - grabX}px`;
    win.style.top  = `${e.clientY - grabY}px`;
  };

  const endDrag = () => {
    if (!dragging) return;
    dragging = false;
    win.classList.remove('dragging');
    window.removeEventListener('pointermove', onMove);
    window.removeEventListener('pointerup', endDrag);
    window.removeEventListener('pointercancel', endDrag);
    clampIntoView(win);
    onChange();
  };

  bar.addEventListener('pointerdown', (e) => {
    if (e.button !== 0 || e.target.closest('button')) return;
    grabX = e.clientX - win.offsetLeft;
    grabY = e.clientY - win.offsetTop;
    dragging = true;
    win.classList.add('dragging');
    window.addEventListener('pointermove', onMove);
    window.addEventListener('pointerup', endDrag);
    window.addEventListener('pointercancel', endDrag);
    e.preventDefault();
  });

  // ── Resize (the CSS grip does the work; just persist the result) ──
  if (typeof ResizeObserver === 'function') {
    let first = true;
    new ResizeObserver(() => {
      if (first) { first = false; return; }   // fires once on observe
      if (!win.hidden && !win.classList.contains('collapsed')) onChange();
    }).observe(win);
  }

  window.addEventListener('resize', () => {
    if (!win.hidden) { clampIntoView(win); onChange(); }
  });
}

// ============================================================
// Editor helpers — line ranges, run selection, comment toggle
// ============================================================

/**
 * The whole lines a textarea selection touches, as character offsets plus the
 * 1-based number of the first line. A bare cursor gives its own line.
 */
function selectedLineRange(textEl) {
  const val = textEl.value;
  const selStart = textEl.selectionStart ?? 0;
  let   selEnd   = textEl.selectionEnd ?? selStart;
  // A selection that ends at the very start of a line (the usual result of
  // dragging down a block) does not include that line.
  if (selEnd > selStart && val[selEnd - 1] === '\n') selEnd--;
  const start = val.lastIndexOf('\n', selStart - 1) + 1;
  const eol   = val.indexOf('\n', selEnd);
  const end   = eol === -1 ? val.length : eol;
  const firstLine = val.slice(0, start).split('\n').length;
  return { start, end, firstLine, hasSelection: selEnd > selStart };
}

const COMMENT_RE = /^(\s*)(#|\/\/) ?/;

/**
 * Comment the selected lines out, or back in if every non-blank one is
 * already a comment. Goes through the editor's own undo stack where the
 * browser allows it.
 */
function toggleComment(textEl) {
  const { start, end } = selectedLineRange(textEl);
  const lines = textEl.value.slice(start, end).split('\n');
  const code  = lines.filter(l => l.trim());
  if (!code.length) return;

  const uncomment = code.every(l => COMMENT_RE.test(l));
  const out = lines.map(l => {
    if (!l.trim()) return l;
    return uncomment ? l.replace(COMMENT_RE, '$1') : `# ${l}`;
  }).join('\n');

  textEl.focus();
  textEl.setSelectionRange(start, end);
  if (!document.execCommand?.('insertText', false, out)) {
    textEl.setRangeText(out, start, end, 'end');
  }
  textEl.setSelectionRange(start, start + out.length);
  textEl.dispatchEvent(new Event('input'));
}

// ============================================================
// Panel wiring
// ============================================================
export function initMacroPanel() {
  const win       = document.getElementById('macro-window');
  const openBtn   = document.getElementById('macroBtn');
  const textEl    = document.getElementById('macroText');
  const selectEl  = document.getElementById('macroSelect');
  const statusEl  = document.getElementById('macro-status');
  const runBtn    = document.getElementById('macroRunBtn');
  const runSelBtn = document.getElementById('macroRunSelBtn');
  const stopBtn   = document.getElementById('macroStopBtn');
  const loopBtn   = document.getElementById('macroLoopBtn');
  const delayEl   = document.getElementById('macroDelay');
  const delayVal  = document.getElementById('macroDelayVal');
  if (!win || !textEl) return;

  const report = (msg, cls) => {
    statusEl.textContent = msg;
    statusEl.className = cls || '';
  };

  // ── Editing ────────────────────────────────────────────────
  // Insert after the cursor's line, so positions can be recorded into the
  // middle of an existing sequence rather than only at the end. Clicking a
  // Rec button takes focus from the editor, but a textarea keeps its caret
  // when it loses focus, so the last place the user clicked is still known.
  // Until they have clicked into it at all, lines go on the end.
  let caretPlaced = false;
  for (const ev of ['focus', 'pointerdown', 'keyup']) {
    textEl.addEventListener(ev, () => { caretPlaced = true; });
  }

  function insertLine(line, what = 'No active device to record') {
    if (!line) { report(what, 'error'); return; }
    const val = textEl.value;
    let at = caretPlaced ? (textEl.selectionEnd ?? val.length) : val.length;
    const eol = val.indexOf('\n', at);
    const cut = eol === -1 ? val.length : eol;
    const head = val.slice(0, cut);
    const text = (head && !head.endsWith('\n') ? '\n' : '') + line;
    textEl.value = head + text + val.slice(cut);
    const caret = (head + text).length;
    textEl.setSelectionRange(caret, caret);
    textEl.focus();
    report(`Inserted ${line.length > 44 ? line.slice(0, 44) + '…' : line}`, 'done');
    autosave();
  }

  document.getElementById('macroRecJointsBtn')
    .addEventListener('click', () => insertLine(recordJointsLine()));
  document.getElementById('macroRecPoseBtn')
    .addEventListener('click', () => insertLine(recordPoseLine()));
  document.getElementById('macroRecGripperBtn')
    .addEventListener('click', () => insertLine(recordGripperLine(), 'No gripper connected to record'));
  document.getElementById('macroRecWaitBtn')
    .addEventListener('click', () => insertLine('wait 1'));

  document.getElementById('macroClearBtn').addEventListener('click', () => {
    if (!textEl.value.trim() || confirm('Clear the macro text?')) {
      textEl.value = '';
      report('Idle', '');
      autosave();
    }
  });

  // ── Window: open, collapse, drag, resize ───────────────────
  const persist = () => saveWindowState(win);

  function setOpen(open) {
    win.hidden = !open;
    openBtn.textContent = `Macro: ${open ? 'ON' : 'OFF'}`;
    openBtn.classList.toggle('active', open);
    if (open) clampIntoView(win);
    persist();
  }

  openBtn.addEventListener('click', () => setOpen(win.hidden));
  document.getElementById('macroCloseBtn').addEventListener('click', () => setOpen(false));
  document.getElementById('macroCollapseBtn').addEventListener('click', () => {
    win.classList.toggle('collapsed');
    persist();
  });

  initWindowChrome(win, persist);

  const wstate = loadWindowState();
  if (wstate.width)  win.style.width  = wstate.width;
  if (wstate.height) win.style.height = wstate.height;
  if (Number.isFinite(wstate.left)) win.style.left = `${wstate.left}px`;
  if (Number.isFinite(wstate.top))  win.style.top  = `${wstate.top}px`;
  win.classList.toggle('collapsed', !!wstate.collapsed);
  setOpen(!!wstate.open);

  // ── Run controls ───────────────────────────────────────────
  const setRunning = (on, btn = runBtn) => {
    for (const b of [runBtn, runSelBtn]) {
      b.disabled = on;
      b.classList.toggle('active', on && b === btn);
    }
    runBtn.textContent    = on && btn === runBtn    ? 'Running…' : 'Run';
    runSelBtn.textContent = on && btn === runSelBtn ? 'Running…' : 'Run Selection';
  };

  runBtn.addEventListener('click', () => {
    if (isMacroRunning()) return;
    setRunning(true);
    runMacro(textEl.value, report, () => setRunning(false));
  });

  // Run only the highlighted lines (or the cursor's line). Highlighting stays
  // in place so the same block can be run again straight away.
  function runSelection() {
    if (isMacroRunning()) return;
    const { start, end, firstLine } = selectedLineRange(textEl);
    const text = textEl.value.slice(start, end);
    setRunning(true, runSelBtn);
    runMacro(text, report, () => setRunning(false), firstLine);
  }
  runSelBtn.addEventListener('click', runSelection);

  document.getElementById('macroCommentBtn')
    .addEventListener('click', () => toggleComment(textEl));

  textEl.addEventListener('keydown', (e) => {
    const mod = e.ctrlKey || e.metaKey;
    if (mod && e.key === 'Enter') {
      e.preventDefault();
      runSelection();
    } else if (mod && (e.key === '/' || e.code === 'Slash')) {
      e.preventDefault();
      toggleComment(textEl);
    }
  });

  stopBtn.addEventListener('click', () => {
    stopMacro();
    report('Stopping…', 'error');
  });

  loopBtn.addEventListener('click', () => {
    _loop = !_loop;
    loopBtn.textContent = `Loop: ${_loop ? 'ON' : 'OFF'}`;
    loopBtn.classList.toggle('active', _loop);
  });

  delayEl.addEventListener('input', () => {
    _stepDelay = parseInt(delayEl.value, 10);
    delayVal.textContent = `${(_stepDelay / 1000).toFixed(1)} s`;
  });
  _stepDelay = parseInt(delayEl.value, 10);

  // ── Saved macros ───────────────────────────────────────────
  function rebuildSelect(selected) {
    selectEl.innerHTML = '<option value="">— unsaved —</option>';
    for (const name of Object.keys(_saved).sort()) {
      const opt = document.createElement('option');
      opt.value = opt.textContent = name;
      selectEl.appendChild(opt);
    }
    selectEl.value = selected && _saved[selected] !== undefined ? selected : '';
  }

  selectEl.addEventListener('change', () => {
    const name = selectEl.value;
    if (!name) return;
    textEl.value = _saved[name] ?? '';
    report(`Loaded "${name}"`, 'done');
    autosave();
  });

  document.getElementById('macroSaveBtn').addEventListener('click', async () => {
    const name = (prompt('Save macro as:', selectEl.value || 'macro') || '').trim();
    if (!name) return;
    _saved[name] = textEl.value;
    await persist();
    rebuildSelect(name);
    report(`Saved "${name}"`, 'done');
  });

  document.getElementById('macroDeleteBtn').addEventListener('click', async () => {
    const name = selectEl.value;
    if (!name) { report('Select a saved macro first', 'error'); return; }
    if (!confirm(`Delete macro "${name}"?`)) return;
    delete _saved[name];
    await persist();
    rebuildSelect('');
    report(`Deleted "${name}"`, 'done');
  });

  // The editor buffer is kept alongside the saved macros so an in-progress
  // sequence survives a reload the same way the scene does.
  let _autosaveTimer = null;
  function autosave() {
    clearTimeout(_autosaveTimer);
    _autosaveTimer = setTimeout(() => persistDraft(textEl.value), 1000);
  }
  textEl.addEventListener('input', autosave);

  Promise.all([loadSaved(), loadDraft()]).then(([, draft]) => {
    if (draft && !textEl.value) textEl.value = draft;
    rebuildSelect('');
  });
}
