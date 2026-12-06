// Three.js visualisation (the "RViz + Gazebo client" of the web app).
// ENU world (x east, y north, z up) -> three.js (x, z, -y).

import * as THREE from 'three';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';
import { HOME, WATER_LEVEL, LAND_H } from '../sim/world.js';

const V = (p) => new THREE.Vector3(p[0], p[2], -p[1]);
const DRONE_SCALE = 2.2; // visual only, a 450-class quad is tiny at village scale

export class Scene3D {
  constructor(container, app) {
    this.app = app;
    this.container = container;
    this.renderer = new THREE.WebGLRenderer({ antialias: true });
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    this.renderer.shadowMap.enabled = true;
    this.renderer.shadowMap.type = THREE.PCFSoftShadowMap;
    this.renderer.domElement.className = 'main';
    container.prepend(this.renderer.domElement);

    this.scene = new THREE.Scene();
    this.camera = new THREE.PerspectiveCamera(55, 1, 0.3, 2000);
    this.camera.position.set(HOME[0] - 30, 35, -HOME[1] + 30);
    this.controls = new OrbitControls(this.camera, this.renderer.domElement);
    this.controls.enableDamping = true;
    this.controls.maxPolarAngle = Math.PI * 0.495;
    this.camMode = 'follow';
    this.followOffset = new THREE.Vector3(-22, 16, 22);

    this._lights();
    this._static();
    this._drone();
    this._dynamic();

    // onboard camera inset (separate small renderer shares the scene)
    this.insetCanvas = document.getElementById('inset-canvas');
    this.insetRenderer = new THREE.WebGLRenderer({ canvas: this.insetCanvas, antialias: false });
    this.insetRenderer.setSize(320, 240, false);
    this.insetCam = new THREE.PerspectiveCamera(48, 4 / 3, 0.5, 400);
    this.insetEvery = 0;

    this.flags = { lidar: true, est: true, plan: true, truth: false };
    this.resize();
    new ResizeObserver(() => this.resize()).observe(container);
  }

  resize() {
    const w = this.container.clientWidth, h = this.container.clientHeight;
    this.renderer.setSize(w, h, false);
    this.camera.aspect = w / Math.max(1, h);
    this.camera.updateProjectionMatrix();
  }

  setCameraMode(m) {
    this.camMode = m;
    if (m === 'top') {
      this.camera.position.set(15, 260, -5 - 0.01);
      this.controls.target.set(15, 0, -5);
    }
  }

  // ------------------------------------------------------------------ setup
  _lights() {
    this.hemi = new THREE.HemisphereLight(0xcfe3ff, 0x3b3424, 0.9);
    this.scene.add(this.hemi);
    this.sun = new THREE.DirectionalLight(0xfff1dc, 2.0);
    this.sun.position.set(-80, 160, 60);
    this.sun.castShadow = true;
    this.sun.shadow.mapSize.set(2048, 2048);
    const sc = this.sun.shadow.camera;
    sc.left = -160; sc.right = 160; sc.top = 160; sc.bottom = -160; sc.far = 500;
    this.scene.add(this.sun);
    this.scene.fog = new THREE.Fog(0x9fb4c8, 180, 520);
    this.scene.background = new THREE.Color(0x9fb4c8);
  }

  _static() {
    // riverbed and flood water
    const bed = new THREE.Mesh(new THREE.PlaneGeometry(900, 900), new THREE.MeshStandardMaterial({ color: 0x4a3f2c, roughness: 1 }));
    bed.rotation.x = -Math.PI / 2;
    bed.receiveShadow = true;
    this.scene.add(bed);
    this.waterMat = new THREE.MeshStandardMaterial({ color: 0x4d6f78, roughness: 0.18, metalness: 0.35, transparent: true, opacity: 0.88 });
    const water = new THREE.Mesh(new THREE.PlaneGeometry(900, 900, 1, 1), this.waterMat);
    water.rotation.x = -Math.PI / 2;
    water.position.y = WATER_LEVEL;
    water.receiveShadow = true;
    this.scene.add(water);
    this.worldGroup = new THREE.Group();
    this.scene.add(this.worldGroup);
    this.builtId = -1;
    this.builtVersion = -1;
  }

  _buildWorld() {
    const w = this.app.sim.world;
    const g = this.worldGroup;
    g.traverse((o) => { if (o.geometry) o.geometry.dispose(); });
    g.clear();
    this.survivorMeshes = new Map();

    const shadow = (m) => { m.castShadow = true; m.receiveShadow = true; return m; };
    // dry land patches
    for (const d of w.dry) {
      const m = shadow(new THREE.Mesh(new THREE.CylinderGeometry(d.r, d.r + 1.5, LAND_H, 40), new THREE.MeshStandardMaterial({ color: d.home ? 0x5f8a3e : 0x8a7a4a, roughness: 1 })));
      m.position.set(d.x, LAND_H / 2, -d.y);
      g.add(m);
      if (d.home) {
        const pad = new THREE.Mesh(new THREE.CircleGeometry(3, 32), new THREE.MeshStandardMaterial({ color: 0x2b2f36 }));
        pad.rotation.x = -Math.PI / 2; pad.position.set(d.x, LAND_H + 0.02, -d.y);
        g.add(pad);
        const h = new THREE.Mesh(new THREE.RingGeometry(2.2, 2.6, 32), new THREE.MeshBasicMaterial({ color: 0xf2c94c }));
        h.rotation.x = -Math.PI / 2; h.position.set(d.x, LAND_H + 0.03, -d.y);
        g.add(h);
        // ground station tent + antenna
        const tent = shadow(new THREE.Mesh(new THREE.ConeGeometry(2.4, 2.4, 4), new THREE.MeshStandardMaterial({ color: 0x2f6fb3 })));
        tent.position.set(d.x + 8, LAND_H + 1.2, -d.y - 4);
        g.add(tent);
        const mast = new THREE.Mesh(new THREE.CylinderGeometry(0.06, 0.06, 6), new THREE.MeshStandardMaterial({ color: 0xcccccc }));
        mast.position.set(d.x + 11, LAND_H + 3, -d.y - 4);
        g.add(mast);
      }
    }
    // buildings
    const wallCols = [0xb9ad97, 0xa6967a, 0xc4b8a2, 0x9c8f7d, 0xb3a38c];
    for (const b of w.boxes) {
      const col = b.kind === 'tank' ? 0x8a9199 : wallCols[Math.floor(Math.abs(b.x * 7 + b.y * 3)) % wallCols.length];
      const m = shadow(new THREE.Mesh(new THREE.BoxGeometry(b.w, b.h, b.d), new THREE.MeshStandardMaterial({ color: col, roughness: 0.95 })));
      m.position.set(b.x, b.h / 2, -b.y);
      g.add(m);
      const roof = shadow(new THREE.Mesh(new THREE.BoxGeometry(b.w + 0.3, 0.25, b.d + 0.3), new THREE.MeshStandardMaterial({ color: b.kind === 'house' ? 0x6f7f8c : 0x5d5a55, roughness: 0.6, metalness: b.kind === 'house' ? 0.4 : 0 })));
      roof.position.set(b.x, b.h + 0.12, -b.y);
      g.add(roof);
    }
    // trees / towers / cranes
    for (const c of w.cyls) g.add(this._cylObj(c));
    // survivors
    for (const s of w.survivors) {
      const grp = new THREE.Group();
      const body = shadow(new THREE.Mesh(new THREE.CapsuleGeometry(0.22, 0.75, 4, 8), new THREE.MeshStandardMaterial({ color: [0xd9480f, 0xc92a2a, 0xe67700, 0x5f3dc4][s.id % 4] })));
      body.position.y = 0.6;
      const head = shadow(new THREE.Mesh(new THREE.SphereGeometry(0.17, 10, 8), new THREE.MeshStandardMaterial({ color: 0x8d5a3b })));
      head.position.y = 1.2;
      const arm = new THREE.Mesh(new THREE.CapsuleGeometry(0.06, 0.6, 3, 6), body.material);
      arm.position.set(0.25, 1.25, 0); arm.rotation.z = -0.4;
      grp.add(body, head, arm);
      grp.position.set(s.x, s.z, -s.y);
      grp.userData = { arm, s };
      const ring = new THREE.Mesh(new THREE.RingGeometry(1.4, 1.8, 32), new THREE.MeshBasicMaterial({ color: 0x0aac23, transparent: true, opacity: 0.9, side: THREE.DoubleSide }));
      ring.rotation.x = -Math.PI / 2; ring.position.y = 0.05; ring.visible = false;
      const beacon = new THREE.Mesh(new THREE.CylinderGeometry(0.08, 0.08, 30, 6), new THREE.MeshBasicMaterial({ color: 0x0aac23, transparent: true, opacity: 0.35 }));
      beacon.position.y = 15; beacon.visible = false;
      grp.add(ring, beacon);
      grp.userData.ring = ring; grp.userData.beacon = beacon;
      g.add(grp);
      this.survivorMeshes.set(s.id, grp);
    }
    // look-alike clutter
    for (const d of w.decoys) {
      let m;
      if (d.name.includes('barrel')) m = new THREE.Mesh(new THREE.CylinderGeometry(0.3, 0.3, 0.8, 12), new THREE.MeshStandardMaterial({ color: 0x1971c2 }));
      else if (d.name.includes('tarp')) m = new THREE.Mesh(new THREE.BoxGeometry(1.6, 0.05, 1.1), new THREE.MeshStandardMaterial({ color: 0xf76707 }));
      else if (d.name.includes('mannequin')) m = new THREE.Mesh(new THREE.CapsuleGeometry(0.2, 0.7, 4, 8), new THREE.MeshStandardMaterial({ color: 0xe9d8c4 }));
      else m = new THREE.Mesh(new THREE.BoxGeometry(0.8, 0.25, 0.6), new THREE.MeshStandardMaterial({ color: d.name.includes('life') ? 0xfa5252 : 0x845ef7 }));
      m.position.set(d.x, d.z + 0.15, -d.y);
      m.rotation.z = d.name.includes('mannequin') ? Math.PI / 2 : 0;
      shadow(m);
      g.add(m);
    }
    this.builtId = w.buildId;
    this.builtVersion = w.version;
    this.nfzMeshes = [];
  }

  _cylObj(c) {
    const grp = new THREE.Group();
    if (c.kind === 'tree') {
      const trunk = new THREE.Mesh(new THREE.CylinderGeometry(0.25, 0.35, c.h * 0.55, 6), new THREE.MeshStandardMaterial({ color: 0x5c4630 }));
      trunk.position.y = c.h * 0.275;
      const crown = new THREE.Mesh(new THREE.SphereGeometry(c.r, 10, 8), new THREE.MeshStandardMaterial({ color: 0x2f6a2e, roughness: 1 }));
      crown.scale.y = (c.h * 0.6) / (2 * c.r);
      crown.position.y = c.h - c.h * 0.3;
      grp.add(trunk, crown);
    } else if (c.kind === 'crane') {
      const mast = new THREE.Mesh(new THREE.BoxGeometry(c.r, c.h, c.r), new THREE.MeshStandardMaterial({ color: 0xf2b705 }));
      mast.position.y = c.h / 2;
      const jib = new THREE.Mesh(new THREE.BoxGeometry(18, 0.8, 0.8), new THREE.MeshStandardMaterial({ color: 0xf2b705 }));
      jib.position.set(5, c.h - 0.6, 0);
      grp.add(mast, jib);
    } else {
      const m = new THREE.Mesh(new THREE.CylinderGeometry(c.r * 0.6, c.r, c.h, 12), new THREE.MeshStandardMaterial({ color: c.name === 'Minaret' ? 0xe9e4d8 : 0xb0b6bd, roughness: 0.8 }));
      m.position.y = c.h / 2;
      grp.add(m);
      const light = new THREE.Mesh(new THREE.SphereGeometry(0.5, 8, 6), new THREE.MeshBasicMaterial({ color: 0xff2020 }));
      light.position.y = c.h + 0.4;
      grp.add(light);
    }
    grp.traverse((o) => { if (o.isMesh) { o.castShadow = true; o.receiveShadow = true; } });
    grp.position.set(c.x, 0, -c.y);
    return grp;
  }

  _drone() {
    const d = new THREE.Group();
    const dark = new THREE.MeshStandardMaterial({ color: 0x24282e, roughness: 0.6, metalness: 0.3 });
    const body = new THREE.Mesh(new THREE.BoxGeometry(0.22, 0.08, 0.16), dark);
    const top = new THREE.Mesh(new THREE.BoxGeometry(0.14, 0.05, 0.1), new THREE.MeshStandardMaterial({ color: 0xd9480f }));
    top.position.y = 0.065;
    d.add(body, top);
    this.props = [];
    const motorAng = [Math.PI / 4, (3 * Math.PI) / 4, (5 * Math.PI) / 4, (7 * Math.PI) / 4];
    motorAng.forEach((a, i) => {
      const L = 0.225;
      const arm = new THREE.Mesh(new THREE.BoxGeometry(L, 0.025, 0.025), dark);
      arm.position.set((Math.cos(a) * L) / 2, 0, (-Math.sin(a) * L) / 2);
      arm.rotation.y = a;
      const motor = new THREE.Mesh(new THREE.CylinderGeometry(0.022, 0.022, 0.04, 10), new THREE.MeshStandardMaterial({ color: 0x9aa4b1, metalness: 0.7 }));
      motor.position.set(Math.cos(a) * L, 0.03, -Math.sin(a) * L);
      const prop = new THREE.Mesh(new THREE.CylinderGeometry(0.127, 0.127, 0.004, 24), new THREE.MeshBasicMaterial({ color: 0xdde3ea, transparent: true, opacity: 0.35 }));
      prop.position.set(Math.cos(a) * L, 0.055, -Math.sin(a) * L);
      const blade = new THREE.Mesh(new THREE.BoxGeometry(0.25, 0.004, 0.02), new THREE.MeshBasicMaterial({ color: 0x111111 }));
      blade.position.copy(prop.position).add(new THREE.Vector3(0, 0.002, 0));
      d.add(arm, motor, prop, blade);
      this.props.push({ prop, blade, i });
    });
    const ledF = new THREE.Mesh(new THREE.SphereGeometry(0.02, 6, 6), new THREE.MeshBasicMaterial({ color: 0x00ff66 }));
    ledF.position.set(0.12, -0.03, 0);
    const ledB = new THREE.Mesh(new THREE.SphereGeometry(0.02, 6, 6), new THREE.MeshBasicMaterial({ color: 0xff2020 }));
    ledB.position.set(-0.12, -0.03, 0);
    const cam = new THREE.Mesh(new THREE.BoxGeometry(0.04, 0.04, 0.04), new THREE.MeshStandardMaterial({ color: 0x111111 }));
    cam.position.set(0.05, -0.07, 0);
    d.add(ledF, ledB, cam);
    d.traverse((o) => { if (o.isMesh) o.castShadow = true; });
    d.scale.setScalar(DRONE_SCALE);
    this.drone = d;
    this.scene.add(d);

    // downward search light (useful at night)
    this.spot = new THREE.SpotLight(0xfff4d6, 0, 80, 0.5, 0.5, 1.2);
    this.scene.add(this.spot, this.spot.target);

    // ghost drone at the EKF estimate
    this.ghost = new THREE.Mesh(new THREE.SphereGeometry(0.5, 12, 10), new THREE.MeshBasicMaterial({ color: 0xe76624, transparent: true, opacity: 0.5, depthTest: false }));
    this.scene.add(this.ghost);
  }

  _dynamic() {
    const mkLine = (color, n, opts = {}) => {
      const geo = new THREE.BufferGeometry();
      geo.setAttribute('position', new THREE.BufferAttribute(new Float32Array(n * 3), 3));
      geo.setDrawRange(0, 0);
      const mat = opts.dashed ? new THREE.LineDashedMaterial({ color, dashSize: 1.2, gapSize: 0.8, transparent: true, opacity: 0.9 })
        : new THREE.LineBasicMaterial({ color, transparent: true, opacity: opts.opacity ?? 0.9 });
      const l = new THREE.Line(geo, mat);
      l.frustumCulled = false;
      this.scene.add(l);
      return l;
    };
    this.trail = mkLine(0xe8f1ff, 6000, { opacity: 0.75 });
    this.estTrail = mkLine(0xe76624, 6000, { opacity: 0.8 });
    this.plan = mkLine(0x5aa9f0, 400, { opacity: 0.55 });
    this.trailN = 0; this.estN = 0;

    this.wpMarker = new THREE.Mesh(new THREE.OctahedronGeometry(0.9), new THREE.MeshBasicMaterial({ color: 0x5aa9f0, wireframe: true }));
    this.scene.add(this.wpMarker);

    // camera footprint
    this.footprint = new THREE.LineLoop(new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(), new THREE.Vector3(), new THREE.Vector3(), new THREE.Vector3()]), new THREE.LineBasicMaterial({ color: 0x8ce99a }));
    this.footprint.frustumCulled = false;
    this.scene.add(this.footprint);

    // lidar
    const lg = new THREE.BufferGeometry();
    lg.setAttribute('position', new THREE.BufferAttribute(new Float32Array(72 * 2 * 3), 3));
    this.lidar = new THREE.LineSegments(lg, new THREE.LineBasicMaterial({ color: 0xff5c5c, transparent: true, opacity: 0.85 }));
    this.lidar.frustumCulled = false;
    this.scene.add(this.lidar);

    // rain
    const N = 6000;
    const rg = new THREE.BufferGeometry();
    const pos = new Float32Array(N * 3);
    for (let i = 0; i < N; i++) { pos[i * 3] = (Math.random() - 0.5) * 160; pos[i * 3 + 1] = Math.random() * 60; pos[i * 3 + 2] = (Math.random() - 0.5) * 160; }
    rg.setAttribute('position', new THREE.BufferAttribute(pos, 3));
    this.rain = new THREE.Points(rg, new THREE.PointsMaterial({ color: 0xaec6dc, size: 0.18, transparent: true, opacity: 0.6 }));
    this.rain.frustumCulled = false;
    this.scene.add(this.rain);

    this.kitMeshes = [];
    this.candMarkers = new THREE.Group();
    this.scene.add(this.candMarkers);
    this.nfzGroup = new THREE.Group();
    this.scene.add(this.nfzGroup);
  }

  resetTrails() { this.trailN = 0; this.estN = 0; this.trail.geometry.setDrawRange(0, 0); this.estTrail.geometry.setDrawRange(0, 0); }

  _push(line, n, p) {
    const arr = line.geometry.attributes.position.array;
    const max = arr.length / 3;
    if (n >= max) { arr.copyWithin(0, 3 * Math.floor(max / 2)); n = Math.floor(max / 2); }
    arr[n * 3] = p.x; arr[n * 3 + 1] = p.y; arr[n * 3 + 2] = p.z;
    n++;
    line.geometry.attributes.position.needsUpdate = true;
    line.geometry.setDrawRange(0, n);
    return n;
  }

  setPlan(wps) {
    const arr = this.plan.geometry.attributes.position.array;
    const pts = [[HOME[0], HOME[1], HOME[2]], ...wps.map((w) => [w.x, w.y, w.z])].slice(0, arr.length / 3);
    pts.forEach((p, i) => { arr[i * 3] = p[0]; arr[i * 3 + 1] = p[2]; arr[i * 3 + 2] = -p[1]; });
    this.plan.geometry.attributes.position.needsUpdate = true;
    this.plan.geometry.setDrawRange(0, pts.length);
  }

  // ------------------------------------------------------------------ per frame
  update(ui, dtReal) {
    const app = this.app, w = app.sim.world, s = app.sim.s, P = app.core.params;
    if (this.builtId !== w.buildId) { this._buildWorld(); this.resetTrails(); }
    else if (this.builtVersion !== w.version) {
      // new unmapped structures
      for (const c of w.cyls) if (c.kind === 'crane' && !c._mesh) { c._mesh = this._cylObj(c); this.worldGroup.add(c._mesh); }
      this.builtVersion = w.version;
    }

    // environment / lighting
    const day = P['env.daylight'], rain = app.sim.rain();
    const sky = new THREE.Color(0x0a0f1a).lerp(new THREE.Color(0x9fb4c8), day).lerp(new THREE.Color(0x5d6670), rain * 0.6 * day);
    this.scene.background.copy(sky);
    this.scene.fog.color.copy(sky);
    this.scene.fog.near = 120 - 80 * rain; this.scene.fog.far = 520 - 300 * rain;
    this.sun.intensity = 0.15 + 2.0 * day * (1 - 0.6 * rain);
    this.hemi.intensity = 0.15 + 0.8 * day;
    this.spot.intensity = day < 0.4 ? 900 * (0.4 - day) : 0;

    // drone pose
    const p = V(s.p);
    this.drone.position.copy(p).add(new THREE.Vector3(0, 0.15, 0));
    const b = new THREE.Vector3(s.b[0], s.b[2], -s.b[1]).normalize();
    const qTilt = new THREE.Quaternion().setFromUnitVectors(new THREE.Vector3(0, 1, 0), b);
    const qYaw = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 1, 0), s.yaw);
    this.drone.quaternion.copy(qTilt.multiply(qYaw));
    for (const pr of this.props) {
      const h = s.motors[pr.i];
      const spin = s.armed && h > 0.05 && !s.crashed;
      pr.blade.rotation.y += spin ? dtReal * 60 * (0.6 + 0.4 * h) * (pr.i % 2 ? 1 : -1) : 0;
      pr.prop.material.color.set(h < 0.05 ? 0xff3b3b : h < 0.9 ? 0xffc078 : 0xdde3ea);
      pr.prop.visible = spin || h < 0.9;
    }
    this.spot.position.copy(p);
    this.spot.target.position.set(p.x, 0, p.z);

    // estimated pose ghost
    const est = ui.est;
    this.ghost.visible = !!est && this.flags.est;
    if (est) this.ghost.position.copy(V(est.position));

    // trails (sampled)
    this._trailT = (this._trailT || 0) + dtReal;
    if (this._trailT > 0.08 && s.armed && !s.landed) {
      this._trailT = 0;
      this.trailN = this._push(this.trail, this.trailN, p);
      if (est) this.estN = this._push(this.estTrail, this.estN, V(est.position));
    }
    this.trail.visible = true;
    this.estTrail.visible = this.flags.est;
    this.plan.visible = this.flags.plan;

    // waypoint marker
    const m = ui.missionInternal;
    const wp = m && m.state === 'SEARCH' && m.wps[m.wpIdx];
    this.wpMarker.visible = !!wp && this.flags.plan;
    if (wp) { this.wpMarker.position.set(wp.x, wp.z, -wp.y); this.wpMarker.rotation.y += dtReal * 2; }

    // camera footprint
    const hfov = (P['perception.hfov'] * Math.PI) / 180;
    const vfov = 2 * Math.atan(Math.tan(hfov / 2) * 0.75);
    const gz = Math.max(w.surfaceHeight(s.p[0], s.p[1]), WATER_LEVEL) + 0.05;
    const agl = Math.max(0.5, s.p[2] - gz);
    const hw = agl * Math.tan(hfov / 2), hh = agl * Math.tan(vfov / 2);
    const fp = this.footprint.geometry.attributes.position.array;
    const corners = [[hw, hh], [-hw, hh], [-hw, -hh], [hw, -hh]];
    corners.forEach(([dx, dy], i) => { fp[i * 3] = s.p[0] + dx; fp[i * 3 + 1] = gz; fp[i * 3 + 2] = -(s.p[1] + dy); });
    this.footprint.geometry.attributes.position.needsUpdate = true;
    this.footprint.visible = !s.landed && !s.crashed;

    // lidar
    const scan = ui.scan;
    this.lidar.visible = this.flags.lidar && !!scan && P['sensors.lidar'] && !s.crashed;
    if (this.lidar.visible) {
      const la = this.lidar.geometry.attributes.position.array;
      let k = 0;
      for (let i = 0; i < scan.ranges.length; i++) {
        const r = scan.ranges[i];
        if (!isFinite(r)) continue;
        const a = scan.angle_min + i * scan.angle_increment;
        la[k++] = s.p[0]; la[k++] = s.p[2]; la[k++] = -s.p[1];
        la[k++] = s.p[0] + Math.cos(a) * r; la[k++] = s.p[2]; la[k++] = -(s.p[1] + Math.sin(a) * r);
      }
      this.lidar.geometry.setDrawRange(0, k / 3);
      this.lidar.geometry.attributes.position.needsUpdate = true;
    }

    // survivors
    const tags = ui.gcsTags;
    const t = app.core.now();
    for (const [id, grp] of this.survivorMeshes || []) {
      const sv = grp.userData.s;
      grp.userData.arm.rotation.z = -0.4 - 0.5 * Math.sin(t * 4 + id);
      const tagged = tags.some((g) => Math.hypot(g.position[0] - sv.x, g.position[1] - sv.y) < 6);
      grp.userData.ring.visible = tagged || this.flags.truth;
      grp.userData.ring.material.color.set(tagged ? 0x0aac23 : 0x868e96);
      grp.userData.beacon.visible = tagged;
    }
    // candidate markers (tracker)
    this.candMarkers.clear();
    for (const tr of ui.tracks || []) {
      if (!tr.confirmed || tr.status === 'survivor') continue;
      const col = tr.status === 'rejected' ? 0x868e96 : tr.status === 'investigating' ? 0xfbb315 : 0x5aa9f0;
      const r = new THREE.Mesh(new THREE.TorusGeometry(2.2, 0.12, 6, 28), new THREE.MeshBasicMaterial({ color: col, transparent: true, opacity: 0.8 }));
      r.rotation.x = Math.PI / 2; r.position.set(tr.pos[0], tr.pos[2] + 0.2, -tr.pos[1]);
      this.candMarkers.add(r);
    }

    // aid kits
    const kits = app.sim.kits;
    while (this.kitMeshes.length < kits.length) {
      const k = new THREE.Mesh(new THREE.BoxGeometry(0.5, 0.35, 0.5), new THREE.MeshStandardMaterial({ color: 0xf03e3e }));
      k.castShadow = true;
      this.scene.add(k); this.kitMeshes.push(k);
    }
    while (this.kitMeshes.length > kits.length) this.scene.remove(this.kitMeshes.pop());
    kits.forEach((k, i) => this.kitMeshes[i].position.copy(V(k.p)).add(new THREE.Vector3(0, 0.2, 0)));

    // no-fly zones
    const zones = w.activeNfz(t);
    if (zones.length !== this.nfzGroup.children.length) {
      this.nfzGroup.clear();
      for (const z of zones) {
        const c = new THREE.Mesh(new THREE.CylinderGeometry(z.r, z.r, 70, 40, 1, true), new THREE.MeshBasicMaterial({ color: 0xff3b3b, transparent: true, opacity: 0.13, side: THREE.DoubleSide, depthWrite: false }));
        c.position.set(z.x, 35, -z.y);
        const ring = new THREE.Mesh(new THREE.RingGeometry(z.r - 0.4, z.r, 64), new THREE.MeshBasicMaterial({ color: 0xff3b3b, side: THREE.DoubleSide }));
        ring.rotation.x = -Math.PI / 2; ring.position.set(z.x, WATER_LEVEL + 0.1, -z.y);
        // helicopter stand-in
        const heli = new THREE.Mesh(new THREE.CapsuleGeometry(1.2, 4, 4, 10), new THREE.MeshStandardMaterial({ color: 0xe03131 }));
        heli.rotation.z = Math.PI / 2; heli.position.set(z.x, 45, -z.y);
        this.nfzGroup.add(c, ring, heli);
      }
    }

    // rain particles follow the drone, fall with wind
    this.rain.visible = rain > 0.03;
    if (this.rain.visible) {
      const ra = this.rain.geometry.attributes.position.array;
      const wnd = app.sim.windAtDrone || [0, 0, 0];
      const n = Math.floor((ra.length / 3) * rain);
      this.rain.geometry.setDrawRange(0, n);
      for (let i = 0; i < n; i++) {
        ra[i * 3 + 1] -= dtReal * 18;
        ra[i * 3] += wnd[0] * dtReal * 0.6; ra[i * 3 + 2] -= wnd[1] * dtReal * 0.6;
        if (ra[i * 3 + 1] < 0) {
          ra[i * 3] = p.x + (Math.random() - 0.5) * 160; ra[i * 3 + 1] = 60; ra[i * 3 + 2] = p.z + (Math.random() - 0.5) * 160;
        }
      }
      this.rain.geometry.attributes.position.needsUpdate = true;
    }

    // camera modes
    if (this.camMode === 'follow') {
      const desired = p.clone().add(this.followOffset);
      this.controls.target.lerp(p, 0.15);
      // keep the user's orbit offset but follow the drone
      const off = this.camera.position.clone().sub(this.controls.target);
      if (!this._follInit) { off.copy(this.followOffset); this._follInit = true; }
      this.camera.position.copy(this.controls.target).add(off);
      void desired;
    }
    this.controls.update();
    this.renderer.render(this.scene, this.camera);

    // onboard camera (15 fps)
    this.insetEvery += dtReal;
    if (this.insetEvery > 1 / 15) {
      this.insetEvery = 0;
      this.insetCam.fov = (vfov * 180) / Math.PI;
      this.insetCam.updateProjectionMatrix();
      this.insetCam.position.set(p.x, p.y - 0.3, p.z);
      this.insetCam.up.set(0, 0, -1); // image up = north
      this.insetCam.lookAt(p.x, 0, p.z);
      const vis = [this.drone.visible, this.ghost.visible, this.lidar.visible, this.footprint.visible, this.wpMarker.visible, this.plan.visible, this.trail.visible, this.estTrail.visible, this.candMarkers.visible];
      this.drone.visible = this.ghost.visible = this.lidar.visible = this.footprint.visible = this.wpMarker.visible = this.plan.visible = this.trail.visible = this.estTrail.visible = this.candMarkers.visible = false;
      this.insetRenderer.render(this.scene, this.insetCam);
      [this.drone.visible, this.ghost.visible, this.lidar.visible, this.footprint.visible, this.wpMarker.visible, this.plan.visible, this.trail.visible, this.estTrail.visible, this.candMarkers.visible] = vis;
      // image degradation
      const fog = app.sim.faults.lensFog;
      const thermal = P['perception.thermal'];
      const light = thermal ? 1 : Math.max(0.12, day * (1 - 0.3 * rain));
      this.insetCanvas.style.filter = `${thermal ? 'grayscale(1) contrast(1.6) ' : ''}blur(${(fog * 5 + rain * 0.8).toFixed(1)}px) brightness(${light.toFixed(2)})`;
    }
  }
}
