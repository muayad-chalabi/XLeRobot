// XLeRobot web control: builds the scene from the server's MuJoCo model, applies the body poses it
// streams, and sends the controls back: held keys, browser gamepads, Joy-Con modes, real-robot commands.

import * as THREE from 'three';
import { OrbitControls } from 'three/addons/OrbitControls.js';

const $ = id => document.getElementById(id);
const css = name => getComputedStyle(document.documentElement).getPropertyValue(name).trim();
const esc = t => String(t).replace(/[&<>"]/g, c => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;' })[c]);

// ------------------------------------------------------------------ renderer and scene (z up)
THREE.Object3D.DEFAULT_UP.set(0, 0, 1);
const renderer = new THREE.WebGLRenderer({ antialias: true });
renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
renderer.shadowMap.enabled = true;
renderer.shadowMap.type = THREE.PCFSoftShadowMap;
$('view').appendChild(renderer.domElement);
renderer.domElement.tabIndex = 0;

const scene = new THREE.Scene();
const camera = new THREE.PerspectiveCamera(40, 1, 0.02, 60);
const controls = new OrbitControls(camera, renderer.domElement);
controls.enableDamping = true;
controls.dampingFactor = 0.12;
function homeView() {
  camera.position.set(1.55, -1.25, 1.15);
  controls.target.set(0, 0, 0.42);
  controls.update();
}
homeView();

scene.add(new THREE.HemisphereLight(0xffffff, 0x8090a0, 1.6));
const sun = new THREE.DirectionalLight(0xffffff, 2.2);
sun.position.set(1.5, -1.0, 3.0);
sun.castShadow = true;
sun.shadow.mapSize.set(2048, 2048);
Object.assign(sun.shadow.camera, { left: -1.2, right: 1.2, top: 1.2, bottom: -1.2, near: 0.5, far: 6 });
sun.shadow.bias = -0.0005;
scene.add(sun, sun.target);

const ground = new THREE.Mesh(new THREE.PlaneGeometry(40, 40), new THREE.MeshStandardMaterial({ roughness: 0.95 }));
ground.receiveShadow = true;
scene.add(ground);
let grid;
function applyTheme() {
  scene.background = new THREE.Color(css('--bg'));
  ground.material.color.set(css('--ground'));
  if (grid) scene.remove(grid);
  grid = new THREE.GridHelper(40, 80, css('--grid'), css('--grid'));
  grid.rotation.x = Math.PI / 2;
  grid.position.z = 0.0005;
  scene.add(grid);
}
applyTheme();
matchMedia('(prefers-color-scheme: dark)').addEventListener('change', applyTheme);

function resize() {
  renderer.setSize(innerWidth, innerHeight);
  camera.aspect = innerWidth / innerHeight;
  camera.updateProjectionMatrix();
}
addEventListener('resize', resize);
resize();

// ------------------------------------------------------------------ robot from the server's model
const bodies = [];
let motorBodies = {};        // motor name -> body indices it moves directly
let info = {};               // variant, title, holonomic, head, z_axes, variants
let realMode = false;
async function loadRobot() {
  const [sc, blob] = await Promise.all([
    fetch('/api/scene').then(r => r.json()),
    fetch('/api/meshes.bin').then(r => r.arrayBuffer()),
  ]);
  const geos = sc.meshes.map(m => {
    const g = new THREE.BufferGeometry();
    g.setAttribute('position', new THREE.BufferAttribute(new Float32Array(blob, m.v_offset, m.nv * 3), 3));
    g.setIndex(new THREE.BufferAttribute(new Uint32Array(blob, m.f_offset, m.nf * 3), 1));
    g.computeVertexNormals();
    return g;
  });
  for (const name of sc.bodies) {
    const grp = new THREE.Group();
    grp.name = name;
    scene.add(grp);
    bodies.push(grp);
  }
  const mats = new Map();
  for (const g of sc.geoms) {
    const key = g.rgba.join(',');
    if (!mats.has(key)) {
      mats.set(key, new THREE.MeshStandardMaterial({
        color: new THREE.Color().setRGB(g.rgba[0], g.rgba[1], g.rgba[2], THREE.SRGBColorSpace),
        roughness: 0.6, metalness: 0.05, flatShading: true, transparent: g.rgba[3] < 1, opacity: g.rgba[3],
      }));
    }
    const geo = g.box ? new THREE.BoxGeometry(...g.box) : geos[g.mesh];
    const mesh = new THREE.Mesh(geo, mats.get(key));
    mesh.position.set(...g.pos);
    mesh.quaternion.set(g.quat[1], g.quat[2], g.quat[3], g.quat[0]);
    mesh.castShadow = mesh.receiveShadow = true;
    mesh.name = g.name;
    mesh.userData.material = mesh.material;
    bodies[g.body].add(mesh);
  }
  motorBodies = sc.motors || {};
  info = sc.info;
  realMode = !!sc.real;
  document.body.classList.toggle('real', realMode);
  document.body.classList.toggle('holo', info.holonomic);
  document.body.classList.toggle('has-head', info.head);
  document.body.classList.toggle('has-z', info.z_axes > 0);
  document.body.classList.toggle('shoulder', sc.z.arm_mount === 'shoulder');
  $('title').textContent = info.title;
  $('mode-tag').textContent = realMode ? 'real robot + twin' : 'digital twin';
  $('base-kind').textContent = { diff: '2 spool wheels', mecanum: '4 mecanum', omni3: '3 omni (LeKiwi)' }[info.base] || info.base;
  $('variants').innerHTML = (info.variants || []).map(v =>
    `<button data-variant="${v}" class="${v === info.variant ? 'on' : ''}">${{ default: 'XLeRobot', lite: 'Lite', max: 'Max' }[v] || v}</button>`).join('');
  $('variants').querySelectorAll('button').forEach(b => {
    b.onclick = () => {
      if (b.dataset.variant === info.variant) return;
      if (realMode && !confirm('Switch the variant? The real robot is stopped (wheels and Z off, arms hold).')) return;
      send({ type: 'switch_variant', variant: b.dataset.variant });
    };
  });
  if (realMode) {
    $('btn-reset').textContent = 'Reset twin';
    $('btn-reset').title = "Put the twin's base back at the origin (the motors stay where they are)";
  }
  if (info.z_axes) {
    $('lift-note').textContent = sc.z.note;
    $('z-label').textContent = sc.z.label;
    $('z-axes').innerHTML = sc.z.axes.map((a, i) => `
      <div class="lift">
        <div class="lift-track"><div class="lift-fill" id="z-fill-${i}"></div><div class="lift-target" id="z-target-${i}"></div></div>
        <div>
          <div class="axis-name">${a.side === 'left' ? 'Left' : 'Right'} arm</div>
          <div class="row"><span>Shoulder at</span><b id="z-top-${i}">– mm</b></div>
          <div class="row"><span>Travel</span><b id="z-pos-${i}">– mm</b></div>
          <div class="row"><span>Drive force</span><b id="z-force-${i}">– N</b></div>
        </div>
      </div>`).join('');
  }
  buildHelp();
  document.title = `${info.title} · control`;
  $('loading').classList.add('hidden');
}

// ------------------------------------------------------------------ help, per variant
function buildHelp() {
  const k = (...ks) => ks.map(x => `<kbd>${x}</kbd>`).join('');
  const rows = [
    ['Keyboard <span class="muted small">(click the 3D view first)</span>'],
    [`${k('I', 'K')} ${k('U', 'O')} or arrows`, 'drive / turn'],
    info.holonomic && [k('J', 'L'), 'strafe left / right'],
    [k('N', 'M'), 'speed level up / down'],
    info.z_axes && [`${k('PgUp', 'PgDn')}`, 'Z up / down (both arms)'],
    info.z_axes && [`${k('Ins', 'Del')} · ${k('Home', 'End')}`, 'left arm Z · right arm Z'],
    info.head && [`${k('<', '>')} ${k(',', '.')} ${k('?')}`, 'head pan, tilt, centre'],
    [`Left arm · right arm (numpad) ${info.z_axes ? '<span class="muted small">fingertip, cart frame</span>' : ''}`],
    [`${k('W', 'S')} · ${k('8', '2')}`, 'forward / back'],
    [`${k('A', 'D')} · ${k('4', '6')}`, 'up / down'],
    [`${k('Q', 'E')} · ${k('7', '9')}`, info.z_axes ? 'left / right' : 'pan left / right'],
    [`${k('Z', 'X')} · ${k('1', '3')}`, 'gripper pitch'],
    [`${k('R', 'F')} · ${k('/', '*')}`, 'gripper roll'],
    [`${k('T', 'G')} · ${k('+', '−')}`, 'gripper open / close'],
    [`${k('C')} · ${k('0')}`, 'home pose'],
    ['Gamepad <span class="muted small">(Start: DRIVE ⇄ ARMS)</span>'],
    ['', `DRIVE: left stick drive${info.holonomic ? ' + strafe' : ' + turn'} · right stick turn${info.head ? ', ↑↓ head tilt · D-pad ←→ head pan' : ''} · D-pad ↑↓ speed level${info.z_axes ? ' · LT/RT Z down/up (hold LB/RB: one arm)' : ''}`],
    ['', `ARMS: left / right stick = left / right arm (↑↓ forward/back, ←→ ${info.z_axes ? 'sideways' : 'pan'}; hold LB / RB: ↑↓ = up/down) · D-pad = left pitch, roll · Y/A, X/B = right pitch, roll · LT / RT gripper · Back home`],
    ['Joy-Con <span class="muted small">(left → left arm, right → right arm; buttons only, not the stick)</span>'],
    [`D-pad ${k('↑', '↓')} ${k('←', '→')}`, `that arm's forward/back, ${info.z_axes ? 'sideways' : 'pan'}`],
    [`${k('SR')} / ${k('SL')}`, 'gripper up / down'],
    [`${k('ZR')} / ${k('ZL')}`, 'toggle its gripper'],
    [`${k('Stick click')}`, 'motion control on / off (orientation)'],
    [`${k('Home')} / ${k('Capture')}`, 'home'],
    [`${k('+')} / ${k('−')}`, 're-calibrate the gyro (lay it flat)'],
    ['', 'With motion on, tilting and twisting the Joy-Con turns the gripper; motion off, it has no pitch/roll. L/R do nothing.'],
    ['', `Right stick: drives the base (forward/back, turn) past a 0.65 dead zone, as a digital switch rather than proportional, so a drifting stick can't creep it. Left stick: unused.`],
  ].filter(Boolean);
  $('help-body').innerHTML = '<table>' + rows.map(r => r.length === 1 ? `<tr><th colspan="2">${r[0]}</th></tr>`
    : (r[0] ? `<tr><td>${r[0]}</td><td>${r[1]}</td></tr>` : `<tr><td colspan="2" class="sub">${r[1]}</td></tr>`)).join('') + '</table>';
  if (realMode) { $('help-body').style.display = 'none'; $('help-toggle').textContent = 'show'; }
}

// ------------------------------------------------------------------ connection
let ws, state = null;
const send = obj => ws && ws.readyState === 1 && ws.send(JSON.stringify(obj));
function connect() {
  ws = new WebSocket(`${location.protocol === 'https:' ? 'wss' : 'ws'}://${location.host}/ws`);
  ws.onopen = () => { $('conn').classList.add('on'); sendKeys(true); lastPads = ''; };
  ws.onclose = () => { $('conn').classList.remove('on'); setTimeout(connect, 1000); };
  ws.onmessage = ev => {
    const msg = JSON.parse(ev.data);
    if (msg.type === 'state') state = msg;
    else if (msg.type === 'reload') location.reload();
    else if (msg.type === 'real_result' && msg.errors.length) realMessage(msg.errors);
    else if (msg.type === 'error') { console.warn(msg.message); realMessage([msg.message]); }
  };
}

// ------------------------------------------------------------------ keyboard
const held = new Set();
const MAPPED = new Set(['i', 'k', 'u', 'o', 'j', 'l', 'n', 'm', 'arrowup', 'arrowdown', 'arrowleft', 'arrowright', 'pageup', 'pagedown',
  'insert', 'delete', 'home', 'end', '<', '>', ',', '.', '?',
  'w', 's', 'a', 'd', 'q', 'e', 'z', 'x', 'r', 'f', 't', 'g', 'c',
  '8', '2', '4', '6', '7', '9', '1', '3', '/', '*', '+', '-', '0']);
let lastSent = '';
function sendKeys(force = false) {
  const s = [...held].sort().join(' ');
  if (!force && s === lastSent) return;
  lastSent = s;
  send({ type: 'keys', down: [...held] });
}
const typing = e => e.target.closest && e.target.closest('input, textarea, select');
addEventListener('keydown', e => {
  if (realMode && e.key === 'Escape') { e.preventDefault(); estop(); return; }
  if (typing(e) || e.ctrlKey || e.metaKey || e.altKey) return;
  const k = e.key.toLowerCase();
  if (!MAPPED.has(k)) return;
  e.preventDefault();
  held.add(k);
  sendKeys();
});
addEventListener('keyup', e => {
  const k = e.key.toLowerCase();
  if (held.delete(k)) sendKeys();
  // shifted keys release under another name ('+' vs '='): drop anything that's no longer down
  if (!e.shiftKey) { for (const h of ['+', '*', '<', '>', '?']) if (held.delete(h)) sendKeys(); }
});
addEventListener('blur', () => { held.clear(); sendKeys(); });
document.addEventListener('visibilitychange', () => { if (document.hidden) { held.clear(); sendKeys(); } });

// ------------------------------------------------------------------ gamepads (browser Gamepad API)
let lastPads = '', lastPadSend = 0;
function pollGamepads(now) {
  const pads = {};
  if (document.hasFocus()) {
    for (const p of navigator.getGamepads ? navigator.getGamepads() : []) {
      if (!p || !p.connected) continue;
      pads[p.index] = {
        name: p.id, mapping: p.mapping,
        axes: p.axes.slice(0, 4).map(a => Math.round(a * 100) / 100),
        buttons: p.buttons.slice(0, 17).map(b => Math.round(b.value * 100) / 100),
      };
    }
  }
  const sig = JSON.stringify(pads);
  // on change (at most 50 Hz), and every 200 ms anyway so a held stick keeps the server's copy fresh
  if ((sig !== lastPads && now - lastPadSend > 20) || (sig !== '{}' && now - lastPadSend > 200)) {
    lastPads = sig;
    lastPadSend = now;
    send({ type: 'gamepads', pads });
  }
}

// ------------------------------------------------------------------ UI
$('btn-reset').onclick = () => send({ type: 'reset' });
$('btn-view').onclick = () => { homeView(); followAnchor = null; };
$('help-toggle').onclick = () => {
  const body = $('help-body'), hidden = body.style.display === 'none';
  body.style.display = hidden ? '' : 'none';
  $('help-toggle').textContent = hidden ? 'hide' : 'show';
};
renderer.domElement.addEventListener('pointerdown', () => renderer.domElement.focus());

const deg = r => (r * 180 / Math.PI);
let levelsBuilt = '';
function renderLevels(b) {
  const sig = b.levels.join(',');
  if (sig !== levelsBuilt) {
    levelsBuilt = sig;
    $('levels').innerHTML = b.levels.map((f, i) => `<button data-level="${i}" title="${(f * b.max_speed).toFixed(2)} m/s">${i + 1}</button>`).join('');
    for (const btn of $('levels').querySelectorAll('button')) btn.onclick = () => send({ type: 'speed_level', level: +btn.dataset.level });
  }
  $('levels').querySelectorAll('button').forEach((btn, i) => btn.classList.toggle('on', i === b.level));
}

let jcSig = '';
function renderJoycons(list) {
  const sig = JSON.stringify(list.map(j => [j.id, j.motion, j.calibrating, j.battery]));
  if (sig !== jcSig) {
    jcSig = sig;
    const el = $('joycons');
    if (!list.length) {
      el.className = 'small muted';
      el.textContent = 'No Joy-Con. Pair them over Bluetooth; they are picked up automatically.';
      return;
    }
    el.className = '';
    el.innerHTML = list.map(j => `
      <div class="jc">
        <div class="jc-head"><b>Joy-Con ${j.side === 'left' ? 'L' : 'R'}</b> <span class="mono small" data-stick="${esc(j.id)}"></span></div>
        <div class="jc-sub small muted">
          <label class="toggle"><input type="checkbox" data-motion="${esc(j.id)}" ${j.motion ? 'checked' : ''}> motion (orientation)</label>
          ${j.calibrating ? '<span class="warn">calibrating: lay it flat and still</span>'
            : `buttons drive the ${j.side} arm${j.side === 'right' ? ' · stick drives the base' : ' · stick unused'}`}
          ${j.battery ? ` · battery ${esc(j.battery)}` : ''} · <button class="link" data-recal="${esc(j.id)}">recalibrate</button></div>
      </div>`).join('');
    el.querySelectorAll('button[data-recal]').forEach(b => { b.onclick = () => send({ type: 'recalibrate', id: b.dataset.recal }); });
    el.querySelectorAll('input[data-motion]').forEach(c => { c.onchange = () => send({ type: 'joycon_motion', id: c.dataset.motion, on: c.checked }); });
  }
  for (const j of list) {        // live, independent of the signature above: the stick moves every tick
    const stickEl = document.querySelector(`[data-stick="${CSS.escape(j.id)}"]`);
    if (!stickEl) continue;
    const [sx, sy] = j.stick;
    const drift = Math.abs(sx) > 0.3 || Math.abs(sy) > 0.3;    // a heads-up well under the right stick's 0.65 dead zone
    stickEl.className = `mono small ${drift ? 'warn' : 'muted'}`;
    stickEl.textContent = `stick ${sx.toFixed(2)}, ${sy.toFixed(2)}`;
  }
}

let padSig = '';
function renderGamepads(list) {
  const sig = JSON.stringify(list);
  if (sig === padSig) return;
  padSig = sig;
  const el = $('gamepads');
  if (!list.length) {
    el.className = 'small muted';
    el.textContent = 'No gamepad. Press a button on one to connect it (this tab must have focus).';
    return;
  }
  el.className = '';
  el.innerHTML = list.map(p => `
    <div class="jc">
      <div class="jc-head"><b title="${esc(p.name)}">Gamepad</b>
        <span class="seg">
          <button data-pad="${esc(p.id)}" data-mode="drive" class="${p.mode === 'drive' ? 'on' : ''}">Drive</button>
          <button data-pad="${esc(p.id)}" data-mode="arms" class="${p.mode === 'arms' ? 'on' : ''}">Arms</button>
        </span></div>
      <div class="jc-sub small muted">${esc(p.name.split('(')[0].trim() || 'standard gamepad')} · Start switches</div>
    </div>`).join('');
  el.querySelectorAll('button[data-pad]').forEach(b => { b.onclick = () => send({ type: 'gamepad_mode', id: b.dataset.pad, mode: b.dataset.mode }); });
}

function renderHud(s) {
  const b = s.base;
  $('base-v').textContent = `${b.v >= 0 ? ' ' : ''}${b.v.toFixed(2)} m/s`;
  $('base-vy').textContent = `${b.vy >= 0 ? ' ' : ''}${b.vy.toFixed(2)} m/s`;
  $('base-w').textContent = `${deg(b.w).toFixed(0)} °/s`;
  $('base-pos').textContent = `${b.x.toFixed(2)}, ${b.y.toFixed(2)} m · ${deg(b.yaw).toFixed(0)}°`;
  renderLevels(b);
  const T = s.z.travel_mm;
  s.z.axes.forEach((L, i) => {
    if (!$(`z-top-${i}`)) return;
    $(`z-top-${i}`).textContent = `${L.top_mm.toFixed(0)} mm`;
    $(`z-pos-${i}`).textContent = `${L.pos_mm.toFixed(0)} / ${T.toFixed(0)} mm`;
    $(`z-force-${i}`).textContent = `${L.force_N.toFixed(1)} N`;
    $(`z-fill-${i}`).style.height = `${100 * L.pos_mm / T}%`;
    $(`z-target-${i}`).style.bottom = `calc(${100 * L.target_mm / T}% - 1px)`;
  });
  if (s.head && 'head_pan' in s.head) $('head').textContent = `${deg(s.head.head_pan).toFixed(0)}° · ${deg(s.head.head_tilt).toFixed(0)}°`;
  for (const side of ['left', 'right']) {
    const a = s.arms[side];
    const who = a.owner.startsWith('joycon') ? 'Joy-Con' : a.owner.startsWith('gamepad') ? 'gamepad' : a.owner;
    $(`arm-${side}`).innerHTML = `${who}${a.motion ? ' (motion)' : ''} · grip ${(a.gripper * 100).toFixed(0)}% · ${a.ik_ok ? '<span class="ok">IK ok</span>' : '<span class="bad">out of reach</span>'}`;
  }
  renderJoycons(s.joycons);
  renderGamepads(s.gamepads || []);
  if (s.real) renderReal(s.real);
  $('simtime').textContent = `t = ${s.t.toFixed(1)} s`;
  $('rtf').textContent = `${s.rtf.toFixed(2)}× real time`;
  const keys = new Set(s.keys);
  document.querySelectorAll('#help kbd').forEach(k => {
    const name = { 'PgUp': 'pageup', 'PgDn': 'pagedown', 'Ins': 'insert', 'Del': 'delete', '−': '-' }[k.textContent] ?? k.textContent.toLowerCase();
    k.classList.toggle('held', keys.has(name));
  });
}

// ------------------------------------------------------------------ real robot
const GROUP_TITLE = { left_arm: 'Left arm', right_arm: 'Right arm', head: 'Head', wheels: 'Wheels', z: 'Z racks' };
const JOINT_LABEL = { 1: 'pan', 2: 'lift', 3: 'elbow', 4: 'flex', 5: 'roll', 6: 'grip' };
const STATE_HELP = {
  on: 'follows the twin', hold: 'torque on, holding still', off: 'torque off',
  homing: 'driving down to the bottom cap', missing: 'not answering', mixed: 'mixed',
};

function estop() { send({ type: 'real_estop' }); realMessage(['Stopped: wheels and Z torque off, arms and head holding.'], 'warn'); }
$('btn-estop').onclick = estop;
$('swap-arms').onclick = () => {
  if (confirm('Swap the left and right arm buses? Both arms go limp (torque off) first.')) send({ type: 'real_swap_arms' });
};

let msgTimer;
function realMessage(errors, cls = 'bad') {
  const el = $('real-msg');
  el.className = `small ${errors.length ? cls : ''}`;
  el.textContent = errors.join(' · ');
  clearTimeout(msgTimer);
  if (errors.length) msgTimer = setTimeout(() => { el.textContent = ''; }, 8000);
}

function chipLabel(name, m) {
  if (m.group.endsWith('_arm')) return `${m.id}<small> ${JOINT_LABEL[name.split('_')[1]]}</small>`;
  if (m.group === 'head') return `${m.id}<small> ${name.replace('head_', '')}</small>`;
  const short = name.replace('_wheel', '').replace('_z', '').split('_').map(w => w[0].toUpperCase()).join('');
  return `${short}<small> id ${m.id}</small>`;
}

function motorChip(name, m) {
  const tip = [`${name} · ${m.bus} bus · ID ${m.id} · ${m.state} (${STATE_HELP[m.state] || ''})`];
  if (m.state !== 'missing') {
    if (m.raw != null) tip.push(`raw ${m.raw}`);
    if (m.pos != null) tip.push(m.kind === 'rack' ? `Z ${(m.pos * 1000).toFixed(1)} mm` : m.kind === 'wheel' ? `${m.pos.toFixed(2)} rad/s` : `${(m.pos * 100).toFixed(0)} % of range`);
    if (m.kind === 'rack' && !m.referenced) tip.push('not referenced');
    tip.push(`${m.volt.toFixed(1)} V · ${m.temp} °C · load ${m.load.toFixed(0)} %`);
  }
  if (m.fault) tip.push(`FAULT: ${m.fault}`);
  return `<span class="chip ${m.fault ? 'fault' : m.state}" title="${esc(tip.join('\n'))}">${chipLabel(name, m)}</span>`;
}

function groupHtml(g, r) {
  const st = r.groups[g];
  const ms = Object.entries(r.motors).filter(([, m]) => m.group === g);
  const busNames = [...new Set(ms.map(([, m]) => m.bus))];
  const seg = ['on', 'hold', 'off'].map(s => `<button data-act="group" data-group="${g}" data-state="${s}"
      class="${st.state === s ? 'on' : ''}" title="${STATE_HELP[s]}">${s === 'on' ? 'Follow' : s[0].toUpperCase() + s.slice(1)}</button>`).join('');
  const subs = busNames.map(bn => {
    const bus = r.buses[bn];
    return bus ? `<span class="muted">${esc(bn)}: ${esc(bus.device)} · ${bus.volt ?? '?'} V · ${bus.rate} Hz</span>`
      : `<span class="bad">${esc(bn)} bus not connected</span>`;
  });
  let extra = '';
  const bus = r.buses[busNames[0]];
  if ((g.endsWith('_arm') || g === 'head') && bus) {
    if (bus.calibrating) {
      const rows = ms.map(([n, m]) => {
        const span = bus.calibrating[m.id] ?? 0;
        return `<span>${m.id} ${esc(n.replace(/^(left|right)_/, ''))}</span><div class="bar-bg"><div class="bar-fg" style="width:${Math.min(100, span / 40.96)}%"></div></div><b>${span}</b>`;
      }).join('');
      extra = `<div class="small warn" style="margin-top:5px">Calibrating (the whole ${esc(busNames[0])} bus): torque is off. Move every joint from end stop to end stop, then save.</div>
        <div class="cal">${rows}</div>
        <div class="grp-actions"><button data-act="cal" data-group="${g}" data-action="save">Save</button>
          <button data-act="cal" data-group="${g}" data-action="cancel">Cancel</button></div>`;
    } else {
      extra = `<div class="grp-actions">
        ${bus.calibrated ? '' : '<span class="small warn">not calibrated: Follow is disabled</span>'}
        <button data-act="cal" data-group="${g}" data-action="start" title="Torque off; record each joint's range">${bus.calibrated ? 'Recalibrate' : 'Calibrate'}</button></div>`;
    }
  }
  if (g === 'wheels') {
    extra = `<div class="grp-actions"><button data-act="wheel_cal" title="Drive a pattern and trim each wheel's forward/backward response">Calibrate wheels</button></div>`;
  }
  if (g === 'z' && bus) {
    const axes = ms.filter(([, m]) => m.state !== 'missing').map(([n, m]) =>
      `${n.startsWith('left') ? 'L' : 'R'} ${m.referenced ? (m.pos != null ? (m.pos * 1000).toFixed(0) + ' mm' : '') : '<span class="warn">not referenced</span>'}`);
    extra = `<div class="small muted grp-sub">${axes.join(' · ') || '–'}</div>
      <div class="grp-actions">
        <button data-act="home_z" title="Drive each present Z down slowly until it stalls on the bottom cap: that is Z = 0">Home</button>
        <button data-act="zero_z" title="The carriages sit on their bottom caps now: call this Z = 0">Z = 0 here</button></div>`;
  }
  return `<div class="grp">
    <div class="grp-head"><b>${GROUP_TITLE[g] || g}</b><span class="seg">${seg}</span></div>
    <div class="small grp-sub">${subs.join('<br>')}</div>
    <div class="chips">${ms.map(([n, m]) => motorChip(n, m)).join('')}</div>
    ${extra}</div>`;
}

let realSig = '', realBuilt = 0, lastReal = null;
function renderReal(r) {
  lastReal = r;
  if (!$('wheel-cal').classList.contains('hidden')) wcRenderNow(r);   // live numbers, even while chips are throttled
  const now = performance.now();
  const sig = JSON.stringify([r.groups, r.buses, Object.values(r.motors).map(m => [m.state, m.fault, m.referenced])]);
  if (sig === realSig && now - realBuilt < 1000) return;
  realSig = sig;
  realBuilt = now;
  $('real-groups').innerHTML = Object.keys(r.groups).map(g => groupHtml(g, r)).join('');
  applyDisabled(r.disabled || {});
}

$('real-groups').addEventListener('click', e => {
  const b = e.target.closest('button[data-act]');
  if (!b) return;
  const d = b.dataset;
  if (d.act === 'group') send({ type: 'real_group', group: d.group, state: d.state });
  else if (d.act === 'wheel_cal') wcOpen();
  else if (d.act === 'cal') {
    if (d.action === 'start' && !confirm('Calibrating turns the torque off on that whole bus: support the arm first. Continue?')) return;
    send({ type: 'real_calibrate', group: d.group, action: d.action });
  } else if (d.act === 'home_z') send({ type: 'real_home_z' });
  else if (d.act === 'zero_z') send({ type: 'real_zero_z' });
});

// twin: grey out motors the twin holds still (red = missing, amber = no calibration / reference)
const disabledMat = {
  missing: new THREE.MeshStandardMaterial({ color: 0xd43d3d, transparent: true, opacity: 0.45, roughness: 0.8, flatShading: true }),
  unmapped: new THREE.MeshStandardMaterial({ color: 0xc98500, transparent: true, opacity: 0.6, roughness: 0.8, flatShading: true }),
};
let disabledSig = '';
function applyDisabled(dis) {
  const sig = JSON.stringify(dis);
  if (sig === disabledSig) return;
  disabledSig = sig;
  const tint = new Map();
  for (const [name, why] of Object.entries(dis)) for (const b of motorBodies[name] || []) tint.set(b, why);
  bodies.forEach((body, i) => {
    for (const mesh of body.children) mesh.material = tint.has(i) ? disabledMat[tint.get(i)] : mesh.userData.material;
  });
}

// ------------------------------------------------------------------ wheel calibration
// A test drive overrides the wheel speeds (real + twin) so target and measured can be compared live;
// trims correct a servo/gearbox that responds differently in its two directions (e.g. "backward turns a
// little" = one wheel under-responds in reverse). Saved to real_robot.local.json, applied immediately.
const WC_PATTERNS = [
  ['forward', 'Forward'], ['backward', 'Backward'],
  ['rotate_left', 'Rotate left'], ['rotate_right', 'Rotate right'],
  ['strafe_left', 'Strafe left'], ['strafe_right', 'Strafe right'],
];
let wcPatternsBuilt = false, wcRunning = false;

function wcOpen() {
  if (!wcPatternsBuilt) {
    wcPatternsBuilt = true;
    const opts = WC_PATTERNS.filter(([p]) => info.holonomic || !p.startsWith('strafe'));
    $('wc-pattern').innerHTML = opts.map(([p, label]) => `<option value="${p}">${label}</option>`).join('');
  }
  $('wheel-cal').classList.remove('hidden');
  if (lastReal) wcRenderNow(lastReal);
}
function wcClose() {
  $('wheel-cal').classList.add('hidden');
  wcRunning = false;
  send({ type: 'real_wheel_test_stop' });
  send({ type: 'real_wheel_autocal_stop' });
}
$('wc-close').onclick = wcClose;
$('wheel-cal').addEventListener('click', e => { if (e.target.id === 'wheel-cal') wcClose(); });

function wcSendStart(extra) {
  wcRunning = true;
  send({ type: 'real_wheel_test_start', pattern: $('wc-pattern').value, speed: +$('wc-speed').value, ...extra });
}
$('wc-start').onclick = () => wcSendStart();
$('wc-stop').onclick = () => { wcRunning = false; send({ type: 'real_wheel_test_stop' }); };
$('wc-pattern').addEventListener('change', () => { if (wcRunning) wcSendStart(); });
$('wc-speed').addEventListener('input', () => {
  $('wc-speed-val').textContent = `${(+$('wc-speed').value).toFixed(1)} rad/s`;
  if (wcRunning) wcSendStart();
});
$('wc-auto-start').onclick = () => send({ type: 'real_wheel_autocal_start', speed: +$('wc-speed').value });
$('wc-auto-stop').onclick = () => send({ type: 'real_wheel_autocal_stop' });

let wcTableSig = '';
function wcRenderNow(r) {
  const wheels = Object.entries(r.motors).filter(([, m]) => m.group === 'wheels');
  const test = r.wheel_test;
  wcRunning = !!test;
  $('wc-start').classList.toggle('on', wcRunning);
  $('wc-running').textContent = test
    ? `running: ${Object.entries(test).map(([n, v]) => `${n.replace('_wheel', '')} ${v.toFixed(2)}`).join(', ')}` : '';
  const sig = JSON.stringify(wheels.map(([n, m]) => [n, m.state]));
  if (sig !== wcTableSig) {
    wcTableSig = sig;
    $('wc-table').innerHTML = `<tr><th>Wheel</th><th>Target</th><th>Measured</th><th>Trim fwd</th><th>Trim rev</th><th></th></tr>` +
      wheels.map(([n, m]) => {
        const trim = (r.wheel_trim && r.wheel_trim[n]) || { pos: 1, neg: 1 };
        return `<tr data-wheel="${esc(n)}">
          <td class="wc-name">${esc(n.replace('_wheel', '').replace(/_/g, ' '))}<br><span class="muted">id ${m.id}</span></td>
          <td class="wc-speed-num" data-f="target">–</td>
          <td class="wc-speed-num" data-f="measured">–</td>
          <td><div class="wc-trim"><input type="range" min="0.5" max="1.5" step="0.01" value="${trim.pos}" data-trim="pos">
              <b data-trim-val="pos">${trim.pos.toFixed(2)}</b></div></td>
          <td><div class="wc-trim"><input type="range" min="0.5" max="1.5" step="0.01" value="${trim.neg}" data-trim="neg">
              <b data-trim-val="neg">${trim.neg.toFixed(2)}</b></div></td>
          <td><div class="wc-single">
              <button data-single="pos" title="Spin this wheel forward on its own">Fwd</button>
              <button data-single="neg" title="Spin this wheel backward on its own">Rev</button></div></td>
        </tr>`;
      }).join('');
    $('wc-table').querySelectorAll('input[data-trim]').forEach(inp => {
      inp.addEventListener('input', () => {
        inp.closest('tr').querySelector(`b[data-trim-val="${inp.dataset.trim}"]`).textContent = (+inp.value).toFixed(2);
      });
      inp.addEventListener('change', () => {
        const row = inp.closest('tr');
        send({ type: 'real_wheel_trim_set', name: row.dataset.wheel, direction: inp.dataset.trim, value: +inp.value });
      });
    });
    $('wc-table').querySelectorAll('button[data-single]').forEach(b => {
      b.onclick = () => wcSendStart({ pattern: 'single', wheel: b.closest('tr').dataset.wheel, direction: b.dataset.single });
    });
  }
  for (const [n, m] of wheels) {
    const row = $('wc-table').querySelector(`tr[data-wheel="${CSS.escape(n)}"]`);
    if (!row) continue;
    const tgt = row.querySelector('[data-f="target"]'), meas = row.querySelector('[data-f="measured"]');
    tgt.textContent = m.target != null ? m.target.toFixed(2) : '–';
    tgt.classList.toggle('off', m.target == null || m.target === 0);
    meas.textContent = m.pos != null ? m.pos.toFixed(2) : '–';
    meas.classList.toggle('wc-mismatch', m.target != null && m.pos != null && Math.abs(m.target) > 0.05
      && Math.abs(m.pos - m.target) > 0.15 * Math.abs(m.target));
    const trim = r.wheel_trim && r.wheel_trim[n];
    if (trim) {
      for (const dir of ['pos', 'neg']) {
        const inp = row.querySelector(`input[data-trim="${dir}"]`);
        if (inp && document.activeElement !== inp && Math.abs(+inp.value - trim[dir]) > 0.002) {
          inp.value = trim[dir];
          row.querySelector(`b[data-trim-val="${dir}"]`).textContent = trim[dir].toFixed(2);
        }
      }
    }
  }
  wcAutoRender(r);
}

function wcAutoRender(r) {
  const a = r.wheel_autocal;
  $('wc-auto-start').classList.toggle('on', !!(a && a.running));
  $('wc-auto-status').textContent = a && a.running ? `calibrating${a.current ? ': ' + a.current.replace('_wheel', '') : '…'}` : '';
  const log = (a && a.log) || [];
  $('wc-auto-log').innerHTML = log.map(e => {
    const ok = e.measured != null && Math.abs(e.measured - e.target) < 0.1 * Math.max(0.3, Math.abs(e.target));
    return `<div class="${ok ? '' : 'warn'}">${esc(e.wheel.replace('_wheel', ''))} ${e.direction}: target ${e.target.toFixed(2)} `
      + `→ ${e.measured != null ? e.measured.toFixed(2) : 'no reading'} rad/s (trim ${e.trim.toFixed(2)})</div>`;
  }).join('');
}

// ------------------------------------------------------------------ frame loop
let followAnchor = null;
const tmp = new THREE.Vector3();
function frame(now) {
  requestAnimationFrame(frame);
  pollGamepads(now || 0);
  if (state && bodies.length) {
    const p = state.poses;
    for (let i = 0; i < bodies.length; i++) {
      const o = i * 7;
      bodies[i].position.set(p[o], p[o + 1], p[o + 2]);
      bodies[i].quaternion.set(p[o + 4], p[o + 5], p[o + 6], p[o + 3]);
    }
    const base = bodies[0].position;
    if ($('follow').checked) {
      if (followAnchor) {
        tmp.copy(base).sub(followAnchor);
        camera.position.add(tmp);
        controls.target.add(tmp);
      }
      followAnchor = base.clone();
    } else followAnchor = null;
    sun.position.set(base.x + 1.5, base.y - 1.0, 3.0);
    sun.target.position.copy(base);
    if (!state.rendered) renderHud(state);
    state.rendered = true;
  }
  controls.update();
  renderer.render(scene, camera);
}

loadRobot().then(() => { connect(); requestAnimationFrame(frame); }).catch(err => {
  $('loading').textContent = `Could not load the robot: ${err.message}`;
  console.error(err);
});
