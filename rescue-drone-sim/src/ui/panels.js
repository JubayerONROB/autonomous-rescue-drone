// DOM panels: parameter server editor, HUD, decision log, fault injection,
// telemetry, survivors (GCS inbox) and ROS introspection (topics, nodes, rqt_graph, /rosout).

import { PARAM_GROUPS, PARAM_SCHEMA, PRESETS, defaultParams } from '../params.js';
import { FAULTS } from '../sim/faults.js';
import { HOME } from '../sim/world.js';

const $ = (s) => document.querySelector(s);
const esc = (s) => String(s).replace(/[&<>"]/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;' }[c]));
const fmtT = (t) => `${String(Math.floor(t / 60)).padStart(2, '0')}:${(t % 60).toFixed(1).padStart(4, '0')}`;
const GROUP_NOTE = { battery: 'applies on the ground', mission: 'next take-off', perception: 'live' };

// ------------------------------------------------------------------ parameters
export function buildParamPanel(app) {
  const root = $('#params');
  const defaults = defaultParams();
  const rows = new Map();
  root.innerHTML = '';
  for (const g of PARAM_GROUPS) {
    const det = document.createElement('details');
    det.className = 'pgroup';
    det.open = ['airframe', 'environment'].includes(g.id);
    det.innerHTML = `<summary><span>${g.label}</span><span class="note">${GROUP_NOTE[g.id] || 'live'}</span></summary>`;
    for (const p of PARAM_SCHEMA.filter((x) => x.group === g.id)) {
      const row = document.createElement('div');
      row.className = 'prow';
      row.dataset.search = `${p.label} ${p.key} ${p.desc}`.toLowerCase();
      const v = app.core.params[p.key];
      if (p.type === 'bool') {
        row.innerHTML = `<div class="switch"><span>${p.label}</span><label class="toggle"><input type="checkbox" ${v ? 'checked' : ''}/><span></span></label></div><div class="pdesc">${p.desc}</div>`;
        row.querySelector('input').addEventListener('change', (e) => app.core.setParam(p.key, e.target.checked));
      } else if (p.type === 'enum') {
        row.innerHTML = `<div class="plabel"><span>${p.label}</span></div><select>${p.options.map((o) => `<option ${o === v ? 'selected' : ''}>${o}</option>`).join('')}</select><div class="pdesc">${p.desc}</div>`;
        row.querySelector('select').addEventListener('change', (e) => app.core.setParam(p.key, e.target.value));
      } else {
        const dec = (String(p.step).split('.')[1] || '').length;
        row.innerHTML = `<div class="plabel"><span>${p.label}</span><span class="pval"></span></div>
          <input type="range" min="${p.min}" max="${p.max}" step="${p.step}" value="${v}"/>${p.desc ? `<div class="pdesc">${p.desc}</div>` : ''}`;
        const input = row.querySelector('input');
        input.addEventListener('input', () => app.core.setParam(p.key, Number(Number(input.value).toFixed(dec))));
        row._fmt = (x) => `${Number(x).toFixed(dec)} ${p.unit || ''}`;
      }
      det.appendChild(row);
      rows.set(p.key, { row, p });
    }
    root.appendChild(det);
  }
  const refresh = (key) => {
    const r = rows.get(key);
    if (!r) return;
    const v = app.core.params[key];
    const { row, p } = r;
    if (p.type === 'bool') row.querySelector('input').checked = !!v;
    else if (p.type === 'enum') row.querySelector('select').value = v;
    else { row.querySelector('input').value = v; row.querySelector('.pval').textContent = row._fmt(v); }
    row.classList.toggle('changed', v !== defaults[key]);
  };
  for (const k of rows.keys()) refresh(k);
  app.core.onParam((k) => refresh(k));

  $('#param-filter').addEventListener('input', (e) => {
    const q = e.target.value.toLowerCase();
    for (const { row } of rows.values()) row.style.display = !q || row.dataset.search.includes(q) ? '' : 'none';
    for (const d of root.querySelectorAll('details')) if (q) d.open = true;
  });

  const sel = $('#preset');
  sel.innerHTML = `<option value="">Scenario presets…</option>` + Object.keys(PRESETS).map((k) => `<option>${k}</option>`).join('');
  sel.addEventListener('change', () => {
    const name = sel.value;
    if (!name) return;
    const preset = PRESETS[name];
    const vals = preset === null ? defaults : preset;
    for (const [k, v] of Object.entries(vals)) app.core.setParam(k, v);
    sel.value = '';
  });
}

// ------------------------------------------------------------------ HUD
const STATUS = { ok: 's-good', warn: 's-warning', serious: 's-serious', bad: 's-critical' };
export function renderHud(ui, app) {
  const s = app.sim.s, est = ui.est, bat = ui.battery, en = ui.energy, fc = ui.fc, link = ui.link, ms = ui.mission;
  const state = ms?.state || 'IDLE';
  const gz = Math.max(app.sim.world.surfaceHeight(s.p[0], s.p[1]), 0.6);
  const gs = Math.hypot(s.v[0], s.v[1]);
  const pct = bat ? bat.percentage * 100 : 0;
  const batCls = !bat ? STATUS.ok : pct < 15 ? STATUS.bad : pct < 30 ? STATUS.warn : STATUS.ok;
  const gpsTxt = !est ? '–' : est.gps_ok ? (est.gps_glitch ? 'GLITCH' : `3D fix σ${est.pos_std.toFixed(1)}m`) : est.flow_ok ? `NO FIX · flow σ${est.pos_std.toFixed(1)}m` : `NO FIX · DR σ${est.pos_std.toFixed(1)}m`;
  const gpsCls = !est ? STATUS.ok : !est.gps_ok ? STATUS.bad : est.gps_glitch ? STATUS.warn : STATUS.ok;
  const linkCls = !link ? STATUS.ok : !link.connected ? STATUS.bad : link.quality < 0.35 ? STATUS.warn : STATUS.ok;
  const wEst = fc ? Math.hypot(...fc.wind_est) : 0;
  const wTrue = Math.hypot(...(app.sim.windAtDrone || [0, 0]).slice(0, 2));
  const margin = en ? en.margin_wh : null;
  const motors = (ui.diag?.motors || [{ health: 1 }, { health: 1 }, { health: 1 }, { health: 1 }]).map((m) => m.health);
  const recall = ms?.pass_recall;
  $('#hud-main').innerHTML = `
    <div class="state"><span class="badge ${state}">${state.replace('_', ' ')}</span>
      <span class="mono" style="color:var(--text-secondary)">${ms && ms.wp_total ? `WP ${Math.min(ms.wp_index + 1, ms.wp_total)}/${ms.wp_total}` : ''}</span></div>
    <div class="reason">${esc(ms?.reason || '')}</div>
    <div class="grid">
      <div><div class="k">Altitude AGL</div><div class="v">${(s.p[2] - gz).toFixed(1)} m</div></div>
      <div><div class="k">Ground speed</div><div class="v">${gs.toFixed(1)} m/s</div></div>
      <div><div class="k">Battery</div><div class="v ${batCls}">${pct.toFixed(0)}% · ${bat ? bat.voltage.toFixed(1) : '–'} V</div></div>
      <div><div class="k">Power</div><div class="v">${bat ? bat.power.toFixed(0) : '–'} W · ${bat ? bat.current.toFixed(1) : '–'} A</div></div>
      <div><div class="k">Energy margin to home</div><div class="v ${margin === null ? '' : margin < 0 ? STATUS.bad : margin < 3 ? STATUS.warn : STATUS.ok}">${margin === null ? '–' : `${margin.toFixed(1)} Wh`}</div></div>
      <div><div class="k">GNSS / EKF</div><div class="v ${gpsCls}" style="font-size:11.5px">${gpsTxt}</div></div>
      <div><div class="k">Telemetry link</div><div class="v ${linkCls}">${link ? (link.connected ? `${(link.quality * 100).toFixed(0)}%` : `LOST ${link.lost_for.toFixed(0)}s`) : '–'}${link?.queued ? ` · ${link.queued} queued` : ''}</div></div>
      <div><div class="k">Wind est / true</div><div class="v">${wEst.toFixed(1)} / ${wTrue.toFixed(1)} m/s</div></div>
    </div>
    <div class="row2">
      <div><div class="k">Motors</div><div class="motors">${motors.map((h) => `<div title="${(h * 100).toFixed(0)}%"><i style="height:${Math.max(4, h * 100)}%;background:${h < 0.15 ? 'var(--critical)' : h < 0.85 ? 'var(--warning)' : 'var(--good)'}"></i></div>`).join('')}</div></div>
      <div><div class="k">Per-pass recall</div><div class="v">${recall == null ? '–' : (recall * 100).toFixed(0) + '%'}</div></div>
      <div><div class="k">Geo-tags</div><div class="v">${ms?.tags ?? 0}</div></div>
      <div><div class="k">Tilt</div><div class="v ${fc?.tilt_saturated ? STATUS.warn : ''}">${((s.tilt * 180) / Math.PI).toFixed(0)}°</div></div>
    </div>`;
}

// ------------------------------------------------------------------ events
export function makeEventLog(onToast) {
  const list = $('#events');
  let filter = 'all';
  const all = [];
  const render = () => {
    const show = all.filter((e) => filter === 'all' || (filter === 'warn' ? e.severity !== 'info' : e.severity === 'critical'));
    list.innerHTML = show.slice().reverse().map((e) => `
      <li class="${e.severity}"><div class="meta"><span class="sev ${e.severity === 'critical' ? 's-critical' : e.severity === 'warn' ? 's-warning' : ''}">${e.severity === 'critical' ? '⛔ CRITICAL' : e.severity === 'warn' ? '⚠ WARNING' : 'ℹ INFO'}</span><span>${fmtT(e.t)} · ${e.state}</span></div>
      <div class="problem">${esc(e.problem)}</div><div class="action">${esc(e.action)}</div></li>`).join('');
  };
  $('#log-filter').addEventListener('change', (e) => { filter = e.target.value; render(); });
  $('#btn-clear-log').addEventListener('click', () => { all.length = 0; render(); });
  return {
    add(e) { all.push(e); if (all.length > 400) all.shift(); render(); if (e.severity !== 'info' || /SURVIVOR CONFIRMED|complete/.test(e.problem)) onToast(e); },
    clear() { all.length = 0; render(); $('#preflight').innerHTML = ''; },
  };
}

export function renderPreflight(m) {
  const icon = { ok: '<span class="s-good">✔</span>', warn: '<span class="s-warning">▲</span>', fail: '<span class="s-critical">✖</span>' };
  $('#preflight').innerHTML = `<div class="preflight"><b>Pre-flight checks</b> – ${m.ok ? '<span class="s-good">GO</span>' : '<span class="s-critical">NO-GO</span>'}
    ${m.checks.map((c) => `<div class="pf">${icon[c.status]}<span>${esc(c.name)}</span><span class="d">${esc(c.detail)}</span></div>`).join('')}</div>`;
}

export function toast(e) {
  const box = $('#toasts');
  const el = document.createElement('div');
  el.className = `toast ${e.severity}`;
  el.innerHTML = `<div class="p">${e.severity === 'critical' ? '⛔' : e.severity === 'warn' ? '⚠' : '✔'} ${esc(e.problem)}</div><div class="a">→ ${esc(e.action)}</div>`;
  box.prepend(el);
  while (box.children.length > 3) box.lastChild.remove();
  setTimeout(() => el.classList.add('fade'), 6000);
  setTimeout(() => el.remove(), 6700);
}

// ------------------------------------------------------------------ faults
export function buildFaultPanel(app) {
  const grid = $('#fault-grid');
  grid.innerHTML = FAULTS.map((f) => `<button data-f="${f.id}" title="${esc(f.desc)}"><span class="ic">${f.icon}</span><span><div class="fl">${f.label}</div><div class="fd">${esc(f.desc)}</div></span></button>`).join('');
  grid.addEventListener('click', (e) => {
    const b = e.target.closest('button[data-f]');
    if (b) app.faults.inject(b.dataset.f);
  });
}
export function renderActiveFaults(app) {
  const t = app.core.now();
  const items = app.faults.active.map((a) => `<li><span>${a.icon} ${esc(a.label)} ${a.detail ? `<span style="color:var(--text-muted)">(${esc(a.detail)})</span>` : ''}</span><span class="mono">${a.until ? Math.max(0, a.until - t).toFixed(0) + ' s' : ''}</span></li>`);
  const s = app.sim.s, f = app.sim.faults;
  s.motors.forEach((h, i) => { if (h < 1) items.push(`<li><span>⚙ Motor ${i + 1} at ${(h * 100).toFixed(0)}%</span><span class="mono">permanent</span></li>`); });
  if (app.sim.battery.damage.capFactor < 1) items.push(`<li><span>🔋 Damaged battery cell</span><span class="mono">permanent</span></li>`);
  if (f.lensFog > 0.02) items.push(`<li><span>🌫 Lens fog ${(f.lensFog * 100).toFixed(0)}%${f.heater ? ' (heater on)' : ''}</span><span></span></li>`);
  for (const c of app.sim.world.cyls.filter((c) => c.kind === 'crane')) items.push(`<li><span>🏗 Unmapped crane at (${c.x.toFixed(0)}, ${c.y.toFixed(0)})</span><span class="mono">${c.h.toFixed(0)} m</span></li>`);
  $('#active-faults').innerHTML = items.length ? items.join('') : '<li class="empty">None – all systems nominal</li>';
}

// ------------------------------------------------------------------ telemetry
export function renderTelemetry(ui, app) {
  const s = app.sim.s, est = ui.est, bat = ui.battery, en = ui.energy, fc = ui.fc, link = ui.link, pq = ui.pq, dg = ui.diag;
  const row = (k, v) => `<span class="k">${k}</span><span class="v">${v}</span>`;
  const err = est ? Math.hypot(est.position[0] - s.p[0], est.position[1] - s.p[1]) : 0;
  $('#telemetry').innerHTML = `
    <h3>Vehicle</h3><div class="kv">
      ${row('Position ENU (true)', `${s.p.map((x) => x.toFixed(1)).join(', ')} m`)}
      ${row('Position ENU (EKF)', est ? est.position.map((x) => x.toFixed(1)).join(', ') + ' m' : '–')}
      ${row('EKF horizontal error (truth)', `${err.toFixed(2)} m`)}
      ${row('EKF σ / heading source', est ? `${est.pos_std.toFixed(2)} m / ${est.heading_source}` : '–')}
      ${row('Accel bias estimate', est?.acc_bias ? est.acc_bias.map((x) => x.toFixed(3)).join(', ') + ' m/s²' : '–')}
      ${row('Mass (live)', `${app.sim.mass().toFixed(2)} kg`)}
      ${row('Thrust / available', `${s.T.toFixed(1)} / ${(s.motors.reduce((a, b) => a + b, 0) * app.core.params['airframe.motor_max_thrust']).toFixed(1)} N`)}
      ${row('Hover throttle', `${((app.sim.mass() * 9.81 / (4 * app.core.params['airframe.motor_max_thrust'])) * 100).toFixed(0)} %`)}
      ${row('Tilt saturated', fc?.tilt_saturated ? '<span class="s-warning">yes</span>' : 'no')}
    </div>
    <h3>Power</h3><div class="kv">
      ${row('Voltage / per cell', bat ? `${bat.voltage.toFixed(2)} V / ${bat.cell_voltage.toFixed(2)} V` : '–')}
      ${row('Current / power', bat ? `${bat.current.toFixed(1)} A / ${bat.power.toFixed(0)} W` : '–')}
      ${row('Remaining', bat ? `${(bat.percentage * 100).toFixed(1)} % · ${bat.remaining_wh.toFixed(1)} Wh` : '–')}
      ${row('Pack health', bat?.health === 'ok' ? 'ok' : '<span class="s-critical">damaged cell</span>')}
      ${row('Hover power (model)', en ? `${en.hover_power.toFixed(0)} W` : '–')}
      ${row('Energy to home (+descent)', en ? `${en.need_wh.toFixed(1)} Wh in ${en.time_home_s.toFixed(0)} s` : '–')}
      ${row('Usable above reserve', en ? `${en.avail_wh.toFixed(1)} Wh` : '–')}
      ${row('Endurance at current draw', en ? `${(en.endurance_s / 60).toFixed(1)} min` : '–')}
    </div>
    <h3>Environment estimate</h3><div class="kv">
      ${row('Wind estimate (drag model)', fc ? `${Math.hypot(...fc.wind_est).toFixed(1)} m/s` : '–')}
      ${row('True wind at drone', `${Math.hypot(...(app.sim.windAtDrone || [0, 0]).slice(0, 2)).toFixed(1)} m/s`)}
      ${row('Air density', `${app.sim.rho().toFixed(3)} kg/m³`)}
      ${row('Rain (effective)', app.sim.rain().toFixed(2))}
    </div>
    <h3>Perception</h3><div class="kv">
      ${row('Pixels on a person', pq ? `${pq.pixels_on_target.toFixed(1)} px` : '–')}
      ${row('Per-frame detect prob.', pq ? `${(pq.expected_recall * 100).toFixed(0)} %` : '–')}
      ${row('Motion blur', pq ? `${pq.blur_px.toFixed(1)} px` : '–')}
      ${row('Lens fog', pq ? `${(pq.lens_fog * 100).toFixed(0)} %` : '–')}
      ${row('Search altitude (adaptive)', ui.mission?.search_alt ? `${ui.mission.search_alt} m` : '–')}
    </div>
    <h3>Links &amp; motors</h3><div class="kv">
      ${row('Telemetry', link ? `${link.connected ? 'connected' : 'LOST'} · RSSI ${link.rssi} dBm · ${link.delivered} delivered` : '–')}
      ${row('ESC health', dg ? dg.motors.map((m, i) => `M${i + 1} ${(m.health * 100).toFixed(0)}%`).join(' ') : '–')}
      ${row('ESC temps', dg ? dg.esc_temp.map((t) => t.toFixed(0) + '°').join(' ') : '–')}
    </div>`;
}

// ------------------------------------------------------------------ survivors
export function renderSurvivors(ui, app) {
  const w = app.sim.world;
  const tags = ui.gcsTags;
  const found = w.survivors.filter((sv) => tags.some((g) => Math.hypot(g.position[0] - sv.x, g.position[1] - sv.y) < 6)).length;
  const falseTags = tags.filter((g) => !w.survivors.some((sv) => Math.hypot(g.position[0] - sv.x, g.position[1] - sv.y) < 6)).length;
  const aided = w.survivors.filter((s) => s.aided).length;
  $('#survivors').innerHTML = `
    <div class="summary"><div><b>${found}/${w.survivors.length}</b><span>survivors located (sim truth)</span></div>
      <div><b>${aided}</b><span>aid kits on target</span></div><div><b>${falseTags}</b><span>false geo-tags</span></div></div>
    <h3>Ground station inbox (${tags.length})</h3>
    ${tags.length ? `<table class="tbl"><tr><th>#</th><th>Lat, Lon</th><th class="num">Conf</th><th class="num">Err*</th><th class="num">Latency</th></tr>
    ${tags.map((g) => {
      const e = w.survivors.reduce((b, sv) => Math.min(b, Math.hypot(g.position[0] - sv.x, g.position[1] - sv.y)), 1e9);
      return `<tr><td>${g.id}</td><td class="mono">${g.latitude.toFixed(6)}, ${g.longitude.toFixed(6)}</td><td class="num">${g.confidence.toFixed(2)}</td><td class="num">${e.toFixed(1)} m</td><td class="num">${g._latency.toFixed(1)} s</td></tr>`;
    }).join('')}</table><p class="hint">*Err = distance to the true survivor (evaluation only, not known to the drone). Latency is longer when tags waited in the queue during a link outage.</p>` : '<p class="hint">No geo-tags received yet.</p>'}
    <h3>Tracker candidates</h3>
    ${(ui.tracks || []).filter((t) => t.confirmed).length ? `<table class="tbl"><tr><th>Track</th><th>Status</th><th class="num">Hits</th><th class="num">Max conf</th></tr>
    ${(ui.tracks || []).filter((t) => t.confirmed).map((t) => `<tr><td>#${t.id}</td><td>${t.status}</td><td class="num">${t.hits}</td><td class="num">${t.maxScore.toFixed(2)}</td></tr>`).join('')}</table>` : '<p class="hint">None.</p>'}
    <h3>Ground truth (hidden from the drone)</h3>
    <table class="tbl"><tr><th>Where</th><th>ENU</th><th>Found</th></tr>
    ${w.survivors.map((sv) => `<tr><td>${sv.where}</td><td class="mono">${sv.x.toFixed(0)}, ${sv.y.toFixed(0)}</td><td>${tags.some((g) => Math.hypot(g.position[0] - sv.x, g.position[1] - sv.y) < 6) ? '<span class="s-good">✔</span>' : '–'}${sv.aided ? ' 🎁' : ''}</td></tr>`).join('')}</table>`;
}

// ------------------------------------------------------------------ ROS
export function makeRosPanel(app) {
  let view = 'topics', echo = null;
  const rosout = [];
  app.core.topics.get('/rosout').subs.push({ node: '/web_ui', cb: (m) => { rosout.push(m); if (rosout.length > 300) rosout.shift(); } });
  $('#ros-view').addEventListener('change', (e) => { view = e.target.value; render(); });
  $('#ros').addEventListener('click', (e) => {
    const tr = e.target.closest('tr[data-topic]');
    if (tr) { echo = echo === tr.dataset.topic ? null : tr.dataset.topic; render(); }
  });
  function render() {
    const core = app.core, el = $('#ros');
    if (view === 'topics') {
      const topics = [...core.topics.values()].sort((a, b) => a.name.localeCompare(b.name));
      el.innerHTML = `<p class="hint">${topics.length} topics · click a row to echo (<span class="mono">ros2 topic echo</span>)</p>
        <table class="tbl"><tr><th>Topic</th><th class="num">Hz</th><th class="num">Subs</th></tr>
        ${topics.map((t) => `<tr class="click" data-topic="${t.name}"><td><div class="mono">${t.name}</div><div style="color:var(--text-muted);font-size:11px">${t.type}</div></td><td class="num">${core.hz(t.name).toFixed(1)}</td><td class="num">${t.subs.length}</td></tr>
          ${echo === t.name ? `<tr><td colspan="3"><div class="echo">${esc(trunc(JSON.stringify(t.last, (k, v) => (typeof v === 'number' ? Number(v.toFixed(4)) : v), 2) || 'no message yet'))}</div></td></tr>` : ''}`).join('')}</table>`;
    } else if (view === 'nodes') {
      const nodes = [...core.nodes.keys()].sort();
      el.innerHTML = nodes.map((n) => {
        const pubs = [...core.topics.values()].filter((t) => t.pubs.has(n)).map((t) => t.name);
        const subs = [...core.topics.values()].filter((t) => t.subs.some((s) => s.node === n)).map((t) => t.name);
        return `<div class="kv" style="margin-bottom:8px;display:block"><b class="mono">/${n}</b>
          <div style="color:var(--text-secondary);margin-top:4px">Publishers:</div><div class="mono" style="font-size:11px">${pubs.join('<br>') || '–'}</div>
          <div style="color:var(--text-secondary);margin-top:4px">Subscriptions:</div><div class="mono" style="font-size:11px">${subs.join('<br>') || '–'}</div></div>`;
      }).join('');
    } else if (view === 'graph') {
      el.innerHTML = `<div class="graph">${graphSvg(core)}</div>`;
    } else {
      el.innerHTML = `<div class="rosout">${rosout.slice().reverse().map((m) => `<div class="${m.level}">[${m.stamp.sec}.${String(Math.floor(m.stamp.nanosec / 1e8))}] [${m.level}] [${m.name}] ${esc(m.msg)}</div>`).join('')}</div>`;
    }
  }
  return { render, isActive: () => document.querySelector('[data-pane="ros"]').classList.contains('active') };
}

function trunc(s) { return s.length > 4000 ? s.slice(0, 4000) + '\n…' : s; }

function graphSvg(core) {
  // three columns: publisher nodes -> topics -> subscriber nodes
  const topics = [...core.topics.values()].filter((t) => t.pubs.size && t.subs.length && !t.name.startsWith('/rosout')).sort((a, b) => a.name.localeCompare(b.name));
  const nodes = [...core.nodes.keys()].sort();
  const rowH = 18, W = 350;
  const H = Math.max(topics.length, nodes.length) * rowH + 20;
  const ny = (i) => 14 + i * ((H - 20) / Math.max(1, nodes.length - 1 || 1));
  const ty = (i) => 14 + i * rowH;
  const xL = 4, xT = 120, xR = 252;
  let s = `<svg width="${W}" height="${H}" viewBox="0 0 ${W} ${H}">`;
  topics.forEach((t, i) => {
    for (const p of t.pubs) s += `<path d="M${xL + 92},${ny(nodes.indexOf(p))} C${xT - 20},${ny(nodes.indexOf(p))} ${xT - 20},${ty(i)} ${xT - 2},${ty(i)}" stroke="#338ced" stroke-opacity=".35" fill="none"/>`;
    for (const sb of new Set(t.subs.map((x) => x.node))) {
      const j = nodes.indexOf(sb);
      if (j < 0) continue;
      s += `<path d="M${xT + 128},${ty(i)} C${xR - 14},${ty(i)} ${xR - 14},${ny(j)} ${xR},${ny(j)}" stroke="#e76624" stroke-opacity=".3" fill="none"/>`;
    }
  });
  nodes.forEach((n, i) => {
    s += `<rect x="${xL}" y="${ny(i) - 7}" width="92" height="14" rx="3" fill="#1c2129" stroke="#338ced"/><text x="${xL + 4}" y="${ny(i) + 3.5}" fill="#e8ebef">${n.slice(0, 15)}</text>`;
    s += `<rect x="${xR}" y="${ny(i) - 7}" width="94" height="14" rx="3" fill="#1c2129" stroke="#e76624"/><text x="${xR + 4}" y="${ny(i) + 3.5}" fill="#e8ebef">${n.slice(0, 15)}</text>`;
  });
  topics.forEach((t, i) => { s += `<text x="${xT}" y="${ty(i) + 3.5}" fill="#9aa4b1">${t.name.slice(0, 22)}</text>`; });
  return s + `</svg><p class="hint">Left: publishing nodes · middle: topics · right: subscribing nodes.</p>`;
}

export function homeLatLon(app) {
  return [app.core.params['env.home_lat'], app.core.params['env.home_lon'], HOME];
}
