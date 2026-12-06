import { SimApp, DT } from './app.js';
import { Scene3D } from './ui/scene3d.js';
import { TimeChart } from './ui/charts.js';
import { Hud3D } from './ui/hud3d.js';
import { RosBridgeClient } from './ros/rosbridge.js';
import {
  buildParamPanel, renderHud, makeEventLog, renderPreflight, toast, buildFaultPanel, renderActiveFaults,
  renderTelemetry, renderSurvivors, makeRosPanel,
} from './ui/panels.js';

const $ = (s) => document.querySelector(s);
const app = new SimApp(7);
window.sim = app; // handy for debugging from the console

// ------------------------------------------------------------------ UI state (a "web_ui" ROS node, like RViz)
const ui = { est: null, battery: null, energy: null, fc: null, link: null, mission: null, diag: null, pq: null, scan: null, det: null, tracks: [], gcsTags: [], missionInternal: null };
const uiNode = app.core.createNode('web_ui');
const sub = (topic, type, key) => uiNode.createSubscription(topic, type, (m) => { ui[key] = m; });
sub('/drone/odom_est', 'nav_msgs/msg/Odometry', 'est');
sub('/drone/battery', 'sensor_msgs/msg/BatteryState', 'battery');
sub('/battery/estimate', 'sim_msgs/msg/EnergyEstimate', 'energy');
sub('/fc/status', 'sim_msgs/msg/FcStatus', 'fc');
sub('/telemetry/link_status', 'sim_msgs/msg/LinkStatus', 'link');
sub('/mission/state', 'sim_msgs/msg/MissionState', 'mission');
sub('/diagnostics', 'diagnostic_msgs/msg/DiagnosticArray', 'diag');
sub('/perception/status', 'sim_msgs/msg/PerceptionStatus', 'pq');
sub('/drone/scan', 'sensor_msgs/msg/LaserScan', 'scan');
sub('/perception/detections', 'vision_msgs/msg/Detection2DArray', 'det');
uiNode.createSubscription('/rescue/candidates', 'sim_msgs/msg/TrackArray', (m) => { ui.tracks = m.tracks; });
uiNode.createSubscription('/gcs/inbox', 'sim_msgs/msg/GcsMessage', (m) => { if (m.kind === 'geotag') ui.gcsTags.push({ ...m.msg, _latency: m.latency }); });
uiNode.createSubscription('/mission/waypoints', 'nav_msgs/msg/Path', (m) => scene.setPlan(m.waypoints));
uiNode.createSubscription('/mission/preflight', 'sim_msgs/msg/PreflightReport', (m) => renderPreflight(m));

const log = makeEventLog(toast);
uiNode.createSubscription('/mission/events', 'sim_msgs/msg/MissionEvent', (e) => log.add(e));
uiNode.createSubscription('/sim/fault_events', 'sim_msgs/msg/FaultEvent', (e) => {
  if (e.state === 'injected') toast({ severity: 'info', problem: `${e.icon} Problem injected: ${e.label}${e.detail ? ' (' + e.detail + ')' : ''}`, action: e.random ? 'Random real-life event – watch how the drone reacts' : 'Manual injection' });
});

// ------------------------------------------------------------------ views
const scene = new Scene3D($('#viewport'), app);
const hud3d = new Hud3D($('#hud3d-canvas'), app);
const hud3dOut = { wind: $('#h3-wind'), bat: $('#h3-bat') };
buildParamPanel(app);
buildFaultPanel(app);
const ros = makeRosPanel(app);

const chartsEl = $('#charts');
const charts = {
  alt: new TimeChart(chartsEl, { title: 'Altitude', unit: 'm', series: [{ name: 'true', color: '#338ced' }, { name: 'EKF', color: '#e76624', dash: [4, 3] }], min: 0 }),
  bat: new TimeChart(chartsEl, { title: 'Battery', unit: '%', series: [{ name: 'SoC', color: '#338ced' }], min: 0, max: 100, fmt: (v) => v.toFixed(0) }),
  spd: new TimeChart(chartsEl, { title: 'Ground speed', unit: 'm/s', series: [{ name: 'speed', color: '#338ced' }], min: 0 }),
  err: new TimeChart(chartsEl, { title: 'EKF position error', unit: 'm', series: [{ name: 'error', color: '#338ced' }], min: 0, fmt: (v) => v.toFixed(2) }),
};

// ------------------------------------------------------------------ controls
let speed = 5, paused = false;
$('#sim-speed').addEventListener('change', (e) => { speed = Number(e.target.value); });
$('#btn-pause').addEventListener('click', () => { paused = !paused; $('#btn-pause').classList.toggle('primary', paused); });
window.addEventListener('keydown', (e) => { if (e.code === 'Space' && e.target === document.body) { e.preventDefault(); $('#btn-pause').click(); } });
for (const [id, cmd] of [['#btn-start', 'start'], ['#btn-hold', 'hold'], ['#btn-resume', 'resume'], ['#btn-rtl', 'rtl'], ['#btn-land', 'land']]) {
  $(id).addEventListener('click', () => app.command(cmd));
}
function doReset(seed) {
  app.reset(seed);
  ui.gcsTags = []; ui.tracks = []; ui.det = null;
  log.clear();
  scene.resetTrails();
  Object.values(charts).forEach((c) => c.clear());
  lastChart = -1;
}
$('#btn-reset').addEventListener('click', () => doReset());
$('#btn-newworld').addEventListener('click', () => doReset(Math.floor(Math.random() * 1e6)));

document.querySelectorAll('.viewbar [data-cam]').forEach((b) => b.addEventListener('click', () => {
  document.querySelectorAll('.viewbar [data-cam]').forEach((x) => x.classList.remove('active'));
  b.classList.add('active');
  scene.setCameraMode(b.dataset.cam);
}));
for (const [id, k] of [['#show-lidar', 'lidar'], ['#show-est', 'est'], ['#show-plan', 'plan'], ['#show-truth', 'truth']]) {
  $(id).addEventListener('change', (e) => { scene.flags[k] = e.target.checked; });
}
document.querySelectorAll('#tabs button').forEach((b) => b.addEventListener('click', () => {
  document.querySelectorAll('#tabs button').forEach((x) => x.classList.toggle('active', x === b));
  document.querySelectorAll('.pane').forEach((p) => p.classList.toggle('active', p.dataset.pane === b.dataset.tab));
  slowUpdate(true);
}));

// rosbridge
const bridge = new RosBridgeClient(app.core, (state, info) => {
  const el = $('#bridge-status');
  el.textContent = state;
  el.className = `pill ${state === 'connected' ? 'ok' : state === 'error' ? 'err' : ''}`;
  el.title = info || '';
  $('#btn-bridge').textContent = state === 'connected' || state === 'connecting' ? 'Disconnect' : 'Connect ROS';
});
$('#btn-bridge').addEventListener('click', () => {
  if (bridge.ws) bridge.disconnect(); else bridge.connect($('#bridge-url').value.trim());
});

// ------------------------------------------------------------------ onboard camera overlay (YOLO boxes)
const ov = $('#inset-overlay').getContext('2d');
function drawOverlay() {
  ov.clearRect(0, 0, 320, 240);
  const P = app.core.params;
  const d = ui.det;
  $('#inset-label').textContent = P['perception.thermal'] ? '/camera/thermal · YOLOv8n' : '/camera/image · YOLOv8n';
  if (d && app.core.now() - (d.header.stamp.sec + d.header.stamp.nanosec * 1e-9) < 0.6) {
    const sx = 320 / d.width, sy = 240 / d.height;
    ov.lineWidth = 2; ov.font = '11px Consolas, monospace';
    for (const b of d.detections) {
      const x = (b.bbox.cx - b.bbox.w / 2) * sx, y = (b.bbox.cy - b.bbox.h / 2) * sy;
      const w = Math.max(8, b.bbox.w * sx), h = Math.max(10, b.bbox.h * sy);
      ov.strokeStyle = b.score > 0.6 ? '#40c057' : '#fbb315';
      ov.strokeRect(x, y, w, h);
      const label = `person ${b.score.toFixed(2)}`;
      ov.fillStyle = 'rgba(0,0,0,.65)'; ov.fillRect(x, y - 13, ov.measureText(label).width + 6, 13);
      ov.fillStyle = '#fff'; ov.fillText(label, x + 3, y - 3);
    }
  }
  // crosshair
  ov.strokeStyle = 'rgba(255,255,255,.35)'; ov.lineWidth = 1;
  ov.beginPath(); ov.moveTo(150, 120); ov.lineTo(170, 120); ov.moveTo(160, 110); ov.lineTo(160, 130); ov.stroke();
  const pq = ui.pq;
  $('#inset-meta').textContent = pq ? `${pq.pixels_on_target.toFixed(0)} px/person · ${P['perception.fps']} FPS` : '';
  if (app.sim.s.crashed) { ov.fillStyle = 'rgba(0,0,0,.8)'; ov.fillRect(0, 0, 320, 240); ov.fillStyle = '#ff6b6b'; ov.font = 'bold 16px sans-serif'; ov.fillText('NO SIGNAL', 115, 125); }
}

// ------------------------------------------------------------------ main loop
let last = performance.now(), acc = 0, lastSlow = 0, lastChart = -1;
function slowUpdate(force = false) {
  const now = performance.now();
  if (!force && now - lastSlow < 200) return;
  lastSlow = now;
  ui.missionInternal = app.mission;
  renderHud(ui, app);
  renderActiveFaults(app);
  const pane = document.querySelector('.pane.active')?.dataset.pane;
  if (pane === 'telemetry') renderTelemetry(ui, app);
  if (pane === 'survivors') renderSurvivors(ui, app);
  if (pane === 'ros') ros.render();
  $('#sim-clock').textContent = `t = ${app.core.now().toFixed(1)} s${paused ? ' ⏸' : ''}`;
  const st = ui.mission?.state || 'IDLE';
  $('#btn-start').disabled = !['IDLE', 'LANDED', 'COMPLETE'].includes(st);
}

function frame(now) {
  const dt = Math.min(0.1, (now - last) / 1000);
  last = now;
  if (!paused) {
    acc += dt * speed;
    let steps = Math.floor(acc / DT);
    const maxSteps = 2500; // keep the UI responsive
    if (steps > maxSteps) { steps = maxSteps; acc = 0; } else acc -= steps * DT;
    app.step(steps);
  }
  // charts at 2 Hz of sim time
  const t = app.core.now();
  if (t - lastChart >= 0.5) {
    lastChart = t;
    const s = app.sim.s, est = ui.est;
    charts.alt.push(t, [s.p[2], est ? est.position[2] : null]);
    charts.bat.push(t, [ui.battery ? ui.battery.percentage * 100 : null]);
    charts.spd.push(t, [Math.hypot(s.v[0], s.v[1])]);
    charts.err.push(t, [est ? Math.hypot(est.position[0] - s.p[0], est.position[1] - s.p[1]) : null]);
    Object.values(charts).forEach((c) => c.draw());
  }
  scene.update(ui, dt);
  hud3d.update(ui, dt, hud3dOut);
  drawOverlay();
  slowUpdate();
  requestAnimationFrame(frame);
}
app.step(50);
requestAnimationFrame(frame);
