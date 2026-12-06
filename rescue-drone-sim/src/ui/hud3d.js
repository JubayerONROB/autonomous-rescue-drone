// HUD 3D widgets: a wind "weather vane" (true 3D wind incl. up/downdraft vs the drone's
// own estimate, with streaming air particles) and a 3D LiPo pack (per-cell charge, colour
// by loaded cell voltage, the RTL decision level and the voltage cut-off level).
// One small WebGL renderer, two scissored viewports.

import * as THREE from 'three';

const W = 312, H = 150, HALF = W / 2;

function label(text, color = '#e8ebef', size = 44) {
  const c = document.createElement('canvas');
  c.width = 128; c.height = 64;
  const g = c.getContext('2d');
  g.font = `bold ${size}px Segoe UI, sans-serif`;
  g.fillStyle = color; g.textAlign = 'center'; g.textBaseline = 'middle';
  g.fillText(text, 64, 34);
  const s = new THREE.Sprite(new THREE.SpriteMaterial({ map: new THREE.CanvasTexture(c), depthTest: false, transparent: true }));
  s.scale.set(0.5, 0.25, 1);
  return s;
}

const lerpColor = (a, b, t) => new THREE.Color(a).lerp(new THREE.Color(b), Math.max(0, Math.min(1, t)));
function cellColor(v) {
  // 3.3 V red -> 3.6 V amber -> 3.95 V green
  return v < 3.6 ? lerpColor(0xdc3c3d, 0xfbb315, (v - 3.3) / 0.3) : lerpColor(0xfbb315, 0x0aac23, (v - 3.6) / 0.35);
}

export class Hud3D {
  constructor(canvas, app) {
    this.app = app;
    this.renderer = new THREE.WebGLRenderer({ canvas, antialias: true, alpha: true });
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    this.renderer.setSize(W, H, false);
    this.renderer.setScissorTest(true);
    this.t = 0; this.acc = 0;
    this._wind();
    this._battery();
  }

  // ------------------------------------------------------------------ wind vane
  _wind() {
    const s = (this.windScene = new THREE.Scene());
    s.add(new THREE.HemisphereLight(0xdde8ff, 0x303540, 2.2));
    this.windCam = new THREE.PerspectiveCamera(40, HALF / H, 0.1, 50);
    this.windCam.position.set(2.6, 2.3, 3.0);
    this.windCam.lookAt(0, -0.1, 0);

    // compass disc
    const disc = new THREE.Mesh(new THREE.CircleGeometry(1.5, 48), new THREE.MeshBasicMaterial({ color: 0x1c2129, transparent: true, opacity: 0.75 }));
    disc.rotation.x = -Math.PI / 2; disc.position.y = -0.6;
    const ring = new THREE.Mesh(new THREE.RingGeometry(1.45, 1.5, 64), new THREE.MeshBasicMaterial({ color: 0x5a6472 }));
    ring.rotation.x = -Math.PI / 2; ring.position.y = -0.59;
    s.add(disc, ring);
    for (let i = 0; i < 36; i++) {
      const a = (i / 36) * Math.PI * 2, long = i % 9 === 0;
      const tick = new THREE.Mesh(new THREE.PlaneGeometry(0.02, long ? 0.18 : 0.08), new THREE.MeshBasicMaterial({ color: long ? 0xc9d1db : 0x5a6472, side: THREE.DoubleSide }));
      tick.rotation.x = -Math.PI / 2; tick.rotation.z = -a;
      tick.position.set(Math.sin(a) * 1.38, -0.585, -Math.cos(a) * 1.38);
      s.add(tick);
    }
    for (const [t, x, z, col] of [['N', 0, -1.75, '#ff6b6b'], ['E', 1.75, 0, '#c9d1db'], ['S', 0, 1.75, '#c9d1db'], ['W', -1.75, 0, '#c9d1db']]) {
      const l = label(t, col); l.position.set(x, -0.55, z); s.add(l);
    }
    // vertical scale pole (shows up/down-draft)
    const pole = new THREE.Mesh(new THREE.CylinderGeometry(0.01, 0.01, 1.6, 6), new THREE.MeshBasicMaterial({ color: 0x3a4350 }));
    pole.position.y = 0.2; s.add(pole);

    // mini drone (heading)
    const d = (this.miniDrone = new THREE.Group());
    const mat = new THREE.MeshStandardMaterial({ color: 0x9aa4b1, metalness: 0.4, roughness: 0.5 });
    for (const a of [Math.PI / 4, -Math.PI / 4]) {
      const arm = new THREE.Mesh(new THREE.BoxGeometry(0.7, 0.04, 0.05), mat);
      arm.rotation.y = a; d.add(arm);
    }
    for (const a of [1, 3, 5, 7]) {
      const r = new THREE.Mesh(new THREE.TorusGeometry(0.12, 0.012, 6, 20), new THREE.MeshBasicMaterial({ color: 0x7d8794 }));
      r.rotation.x = Math.PI / 2; r.position.set(Math.cos((a * Math.PI) / 4) * 0.25, 0.03, -Math.sin((a * Math.PI) / 4) * 0.25);
      d.add(r);
    }
    const nose = new THREE.Mesh(new THREE.ConeGeometry(0.06, 0.18, 8), new THREE.MeshBasicMaterial({ color: 0x40c057 }));
    nose.rotation.z = -Math.PI / 2; nose.position.x = 0.2; d.add(nose);
    s.add(d);

    this.trueArrow = new THREE.ArrowHelper(new THREE.Vector3(1, 0, 0), new THREE.Vector3(), 1, 0x338ced, 0.25, 0.14);
    this.estArrow = new THREE.ArrowHelper(new THREE.Vector3(1, 0, 0), new THREE.Vector3(0, -0.02, 0), 1, 0xe76624, 0.22, 0.12);
    for (const a of [this.trueArrow, this.estArrow]) { a.line.material.linewidth = 2; s.add(a); }
    // thicker shaft for the true wind
    this.trueShaft = new THREE.Mesh(new THREE.CylinderGeometry(0.025, 0.025, 1, 8), new THREE.MeshBasicMaterial({ color: 0x338ced }));
    s.add(this.trueShaft);

    // streaming air particles
    const N = 160;
    const g = new THREE.BufferGeometry();
    const p = new Float32Array(N * 3);
    for (let i = 0; i < N * 3; i++) p[i] = (Math.random() - 0.5) * 3;
    g.setAttribute('position', new THREE.BufferAttribute(p, 3));
    this.air = new THREE.Points(g, new THREE.PointsMaterial({ color: 0xa5d8ff, size: 0.045, transparent: true, opacity: 0.75 }));
    s.add(this.air);
  }

  // ------------------------------------------------------------------ battery pack
  _battery() {
    const s = (this.batScene = new THREE.Scene());
    s.add(new THREE.HemisphereLight(0xffffff, 0x303540, 1.6));
    const dl = new THREE.DirectionalLight(0xffffff, 1.6); dl.position.set(2, 3, 2); s.add(dl);
    this.batCam = new THREE.PerspectiveCamera(36, HALF / H, 0.1, 50);
    this.batCam.position.set(0.6, 1.4, 4.4);
    this.batCam.lookAt(0, 0.05, 0);
    this.pack = new THREE.Group();
    s.add(this.pack);
    this.cellN = 0;

    const N = 40;
    const g = new THREE.BufferGeometry();
    g.setAttribute('position', new THREE.BufferAttribute(new Float32Array(N * 3), 3));
    this.flow = new THREE.Points(g, new THREE.PointsMaterial({ color: 0xffd43b, size: 0.06, transparent: true, opacity: 0.9 }));
    this.flowPhase = Array.from({ length: N }, () => Math.random());
    s.add(this.flow);
  }

  _buildPack(n) {
    const p = this.pack;
    p.traverse((o) => { if (o.geometry) o.geometry.dispose(); });
    p.clear();
    this.cells = [];
    this.cellH = 1.3;
    const r = 0.17, gap = 0.4, w = (n - 1) * gap;
    const shell = new THREE.Mesh(new THREE.BoxGeometry(w + 0.55, this.cellH + 0.22, 0.5), new THREE.MeshStandardMaterial({ color: 0x2b323c, transparent: true, opacity: 0.22, depthWrite: false }));
    const edges = new THREE.LineSegments(new THREE.EdgesGeometry(shell.geometry), new THREE.LineBasicMaterial({ color: 0x6b7480 }));
    p.add(shell, edges);
    for (let i = 0; i < n; i++) {
      const x = -w / 2 + i * gap;
      const sleeve = new THREE.Mesh(new THREE.CylinderGeometry(r, r, this.cellH, 20, 1, true), new THREE.MeshStandardMaterial({ color: 0x9aa4b1, transparent: true, opacity: 0.16, side: THREE.DoubleSide, depthWrite: false }));
      sleeve.position.x = x;
      const fill = new THREE.Mesh(new THREE.CylinderGeometry(r * 0.88, r * 0.88, 1, 20), new THREE.MeshStandardMaterial({ color: 0x0aac23, emissive: 0x0aac23, emissiveIntensity: 0.25, roughness: 0.4 }));
      fill.position.x = x;
      const cap = new THREE.Mesh(new THREE.CylinderGeometry(r * 0.45, r * 0.45, 0.06, 12), new THREE.MeshStandardMaterial({ color: 0xc9d1db, metalness: 0.8 }));
      cap.position.set(x, this.cellH / 2 + 0.03, 0);
      p.add(sleeve, fill, cap);
      this.cells.push(fill);
    }
    const plane = (color) => {
      const m = new THREE.Mesh(new THREE.BoxGeometry(w + 0.7, 0.018, 0.62), new THREE.MeshBasicMaterial({ color, transparent: true, opacity: 0.85 }));
      p.add(m); return m;
    };
    this.rtlPlane = plane(0xe76624);
    this.cutPlane = plane(0xdc3c3d);
    this.rtlLabel = label('RTL', '#ffa94d', 40); this.rtlLabel.scale.set(0.42, 0.21, 1);
    this.cutLabel = label('CUT', '#ff6b6b', 40); this.cutLabel.scale.set(0.42, 0.21, 1);
    p.add(this.rtlLabel, this.cutLabel);
    this.packHalfW = w / 2 + 0.35;
    this.cellN = n;
  }

  // ------------------------------------------------------------------ per frame
  update(ui, dt, out) {
    this.t += dt;
    this.acc += dt;
    if (this.acc < 1 / 30) return;
    const step = this.acc; this.acc = 0;
    const app = this.app, s = app.sim.s, P = app.core.params;

    // ---- wind
    const w = app.sim.windAtDrone || [0, 0, 0];
    const v3 = new THREE.Vector3(w[0], w[2], -w[1]);
    const sp = v3.length();
    const scale = (x) => Math.min(1.45, 0.15 + x * 0.11);
    const danger = sp / P['failsafe.max_wind'];
    const col = danger > 1 ? 0xdc3c3d : danger > 0.75 ? 0xfbb315 : 0x338ced;
    if (sp > 0.05) {
      const dir = v3.clone().normalize();
      const L = scale(sp);
      // arrow shows where the air is going, centred on the drone
      const origin = dir.clone().multiplyScalar(-L / 2);
      this.trueArrow.position.copy(origin);
      this.trueArrow.setDirection(dir);
      this.trueArrow.setLength(L, 0.25, 0.14);
      this.trueArrow.setColor(col);
      this.trueShaft.material.color.set(col);
      this.trueShaft.scale.y = Math.max(0.01, L - 0.25);
      this.trueShaft.position.copy(origin.clone().add(dir.clone().multiplyScalar((L - 0.25) / 2)));
      this.trueShaft.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), dir);
    }
    this.trueArrow.visible = this.trueShaft.visible = sp > 0.05;
    const we = ui.fc?.wind_est || [0, 0];
    const ve = new THREE.Vector3(we[0], 0, -we[1]);
    const se = ve.length();
    this.estArrow.visible = se > 0.1 && !!ui.fc;
    if (this.estArrow.visible) {
      const L = scale(se), dir = ve.normalize();
      this.estArrow.position.copy(dir.clone().multiplyScalar(-L / 2)).setY(-0.35);
      this.estArrow.setDirection(dir);
      this.estArrow.setLength(L, 0.22, 0.12);
    }
    this.miniDrone.rotation.set(0, s.yaw, 0);
    // tilt the mini drone like the real one
    this.miniDrone.rotation.x = s.b[1] * 0.8; this.miniDrone.rotation.z = -s.b[0] * 0.8;
    const ap = this.air.geometry.attributes.position.array;
    const k = step * 0.12;
    for (let i = 0; i < ap.length; i += 3) {
      ap[i] += v3.x * k + (Math.random() - 0.5) * 0.004 * sp;
      ap[i + 1] += v3.y * k;
      ap[i + 2] += v3.z * k;
      for (let j = 0; j < 3; j++) {
        const lim = j === 1 ? 1.0 : 1.5;
        if (ap[i + j] > lim) ap[i + j] -= 2 * lim; else if (ap[i + j] < -lim) ap[i + j] += 2 * lim;
      }
    }
    this.air.geometry.attributes.position.needsUpdate = true;
    this.air.material.opacity = Math.min(0.85, 0.15 + sp * 0.07);
    // slow orbit for depth perception
    const ang = 0.75 + Math.sin(this.t * 0.25) * 0.35;
    this.windCam.position.set(Math.sin(ang) * 3.9, 2.3, Math.cos(ang) * 3.9);
    this.windCam.lookAt(0, -0.1, 0);

    // ---- battery
    const bat = ui.battery, en = ui.energy;
    const n = bat?.cells ?? P['battery.cells'];
    if (n !== this.cellN) this._buildPack(n);
    const soc = Math.max(0, Math.min(1, bat ? bat.percentage : P['battery.initial_soc'] / 100));
    const cellV = bat ? bat.cell_voltage : 4.2;
    const dmg = app.sim.battery.damage;
    this.cells.forEach((c, i) => {
      // a damaged cell is drawn lower and sagging (per-cell balance-lead view)
      const weak = dmg.capFactor < 1 && i === 0;
      const lvl = Math.max(0.02, weak ? soc * 0.75 : soc);
      const v = weak ? cellV - dmg.dv : cellV + (dmg.capFactor < 1 ? dmg.dv / Math.max(1, n - 1) : 0);
      c.scale.y = lvl * this.cellH;
      c.position.y = -this.cellH / 2 + (lvl * this.cellH) / 2;
      const colr = cellColor(v);
      c.material.color.copy(colr); c.material.emissive.copy(colr);
      c.material.emissiveIntensity = 0.15 + 0.25 * (0.5 + 0.5 * Math.sin(this.t * (2 + (bat?.current ?? 0) / 6)));
    });
    const y = (f) => -this.cellH / 2 + Math.max(0, Math.min(1, f)) * this.cellH;
    let cutF = en?.soc_cutoff ?? 0, rtlF = null;
    if (bat && en) {
      const fullWh = bat.capacity_ah * bat.cells * 3.7;
      rtlF = cutF + (en.need_wh + en.reserve_wh) / fullWh;
    }
    this.cutPlane.position.y = y(cutF); this.cutLabel.position.set(this.packHalfW + 0.25, y(cutF), 0.1);
    this.rtlPlane.visible = this.rtlLabel.visible = rtlF !== null;
    if (rtlF !== null) { this.rtlPlane.position.y = y(rtlF); this.rtlLabel.position.set(-this.packHalfW - 0.25, y(rtlF), 0.1); }
    this.pack.rotation.y = Math.sin(this.t * 0.4) * 0.35;
    // current flow particles leaving the pack (speed ~ current)
    const fp = this.flow.geometry.attributes.position.array;
    const I = bat?.current ?? 0;
    this.flow.visible = I > 0.5;
    this.flowPhase.forEach((ph, i) => {
      this.flowPhase[i] = (ph + step * (0.15 + I / 40)) % 1;
      const t = this.flowPhase[i];
      const side = i % 2 ? 1 : -1;
      fp[i * 3] = side * (0.25 + 0.05 * Math.sin(i));
      fp[i * 3 + 1] = this.cellH / 2 + 0.1 + t * 0.6;
      fp[i * 3 + 2] = 0;
    });
    this.flow.geometry.attributes.position.needsUpdate = true;
    this.flow.rotation.y = this.pack.rotation.y;

    // ---- render both viewports
    const r = this.renderer;
    r.setViewport(0, 0, HALF, H); r.setScissor(0, 0, HALF, H);
    r.render(this.windScene, this.windCam);
    r.setViewport(HALF, 0, HALF, H); r.setScissor(HALF, 0, HALF, H);
    r.render(this.batScene, this.batCam);

    // ---- text overlay
    if (out) {
      const fromDeg = ((Math.atan2(-w[0], -w[1]) * 180) / Math.PI + 360) % 360;
      const vz = w[2];
      out.wind.innerHTML = `<b style="color:${danger > 1 ? 'var(--critical)' : danger > 0.75 ? 'var(--warning)' : 'var(--text-primary)'}">${sp.toFixed(1)} m/s</b> ↙${fromDeg.toFixed(0)}°` +
        `<br>${vz < -0.3 ? '↓' : vz > 0.3 ? '↑' : '·'} ${Math.abs(vz).toFixed(1)} vert · est ${se.toFixed(1)}`;
      const margin = en ? en.margin_wh : null;
      out.bat.innerHTML = `<b>${(soc * 100).toFixed(0)}%</b> ${cellV.toFixed(2)} V/c` +
        `<br>${I.toFixed(0)} A ${bat ? bat.power.toFixed(0) : 0} W${margin !== null ? ` <span style="color:${margin < 0 ? 'var(--critical)' : margin < 3 ? 'var(--warning)' : 'var(--good)'}">${margin >= 0 ? '+' : ''}${margin.toFixed(1)}Wh</span>` : ''}`;
    }
  }
}
