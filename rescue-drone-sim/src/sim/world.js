// Simulated world (the "Gazebo" side): flooded village, obstacles, survivors,
// safe landing sites, no-fly zones, wind field and fault state. ENU frame, metres.

export function mulberry32(seed) {
  let a = seed >>> 0;
  return () => {
    a |= 0; a = (a + 0x6d2b79f5) | 0;
    let t = Math.imul(a ^ (a >>> 15), 1 | a);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

export function gauss(rng) {
  let u = 0, v = 0;
  while (u === 0) u = rng();
  while (v === 0) v = rng();
  return Math.sqrt(-2 * Math.log(u)) * Math.cos(2 * Math.PI * v);
}

export const HOME = [-105, -85, 1.0];
export const LAND_H = 1.0; // dry ground is 1 m above the riverbed, 0.4 m above the flood
export const BOUNDS = { xmin: -130, xmax: 130, ymin: -110, ymax: 110 };
export const WATER_LEVEL = 0.6;

export class World {
  constructor(seed = 7) {
    this.seed = seed;
    this.build();
  }

  build() {
    const rng = mulberry32(this.seed);
    this.rng = mulberry32(this.seed * 31 + 1); // runtime randomness
    this.boxes = [];     // buildings {x,y,w,d,h,kind}
    this.cyls = [];      // trees/towers {x,y,r,h,kind}
    this.dry = [];       // dry land patches / landing sites {x,y,r,name}
    this.survivors = [];
    this.nfz = [];       // {x,y,r,until,label}
    this.version = 0;    // bumps when geometry changes (for the renderer)
    this.buildId = (this.buildId || 0) + 1;

    this.dry.push({ x: HOME[0], y: HOME[1], r: 16, name: 'Home / GCS', home: true });
    this.dry.push({ x: 60, y: -70, r: 14, name: 'Embankment' });
    this.dry.push({ x: -40, y: 70, r: 12, name: 'School yard' });
    this.dry.push({ x: 95, y: 55, r: 11, name: 'Raised road' });

    const clear = (x, y, m) => {
      for (const d of this.dry) if (Math.hypot(x - d.x, y - d.y) < d.r + m) return false;
      for (const b of this.boxes) if (Math.abs(x - b.x) < b.w / 2 + m && Math.abs(y - b.y) < b.d / 2 + m) return false;
      for (const c of this.cyls) if (Math.hypot(x - c.x, y - c.y) < c.r + m) return false;
      return true;
    };

    // Village houses
    let tries = 0;
    while (this.boxes.length < 26 && tries++ < 2000) {
      const x = -95 + rng() * 215, y = -80 + rng() * 175;
      const w = 7 + rng() * 9, d = 6 + rng() * 8;
      if (!clear(x, y, Math.max(w, d) / 2 + 4)) continue;
      const h = rng() < 0.75 ? 3.5 + rng() * 5 : 9 + rng() * 9;
      this.boxes.push({ x, y, w, d, h, kind: h > 9 ? 'building' : 'house' });
    }
    // Tall structures that rise above the search altitude
    this.cyls.push({ x: 20, y: 18, r: 1.6, h: 38, kind: 'tower', name: 'Telecom tower' });
    this.cyls.push({ x: -55, y: -10, r: 2.4, h: 31, kind: 'tower', name: 'Minaret' });
    this.boxes.push({ x: 70, y: 0, w: 8, d: 8, h: 30, kind: 'tank', name: 'Water tank' });
    // Trees
    tries = 0;
    while (this.cyls.filter((c) => c.kind === 'tree').length < 45 && tries++ < 3000) {
      const x = -120 + rng() * 245, y = -100 + rng() * 205;
      if (!clear(x, y, 3)) continue;
      if (Math.hypot(x - HOME[0], y - HOME[1]) < 25) continue;
      this.cyls.push({ x, y, r: 1.6 + rng() * 1.6, h: 7 + rng() * 10, kind: 'tree' });
    }

    // Survivors: on roofs, on dry patches, on debris in water
    const roofs = this.boxes.filter((b) => b.kind === 'house').slice(0, 6);
    roofs.forEach((b, i) => {
      if (i % 2 === 0 || i === 5) this.survivors.push(this._surv(b.x + (rng() - 0.5) * b.w * 0.5, b.y + (rng() - 0.5) * b.d * 0.5, b.h, 'rooftop', 0.1));
    });
    this.survivors.push(this._surv(62, -66, LAND_H, 'embankment', 0));
    this.survivors.push(this._surv(57, -73, LAND_H, 'embankment', 0));
    this.survivors.push(this._surv(-38, 67, LAND_H, 'school yard', 0.2));
    let added = 0; tries = 0;
    while (added < 4 && tries++ < 500) {
      const x = -60 + rng() * 170, y = -55 + rng() * 120;
      if (!clear(x, y, 4)) continue;
      this.survivors.push(this._surv(x, y, WATER_LEVEL, 'debris in water', 0.35));
      added++;
    }
    // a survivor under trees (heavy occlusion)
    const tree = this.cyls.find((c) => c.kind === 'tree' && c.x > -60 && c.x < 100 && c.y > -60 && c.y < 70);
    if (tree) this.survivors.push(this._surv(tree.x + tree.r + 0.6, tree.y, WATER_LEVEL, 'under tree canopy', 0.65));
    this.survivors.forEach((s, i) => { s.id = i; });

    // Look-alike clutter (clothes on a line, orange tarp, floating barrel): YOLO false positives
    this.decoys = [];
    tries = 0;
    const names = ['orange tarp', 'clothes pile', 'floating barrel', 'life-jacket on debris', 'mannequin'];
    while (this.decoys.length < 5 && tries++ < 500) {
      const x = -70 + rng() * 180, y = -60 + rng() * 130;
      if (!clear(x, y, 3)) continue;
      this.decoys.push({ id: 100 + this.decoys.length, x, y, z: WATER_LEVEL, name: names[this.decoys.length], likeness: 0.35 + rng() * 0.25 });
    }
  }

  _surv(x, y, z, where, occlusion) {
    return { x, y, z, where, occlusion, found: false, tagged: false, aided: false };
  }

  surfaceHeight(x, y) {
    let h = 0;
    for (const d of this.dry) if (Math.hypot(x - d.x, y - d.y) < d.r) { h = LAND_H; break; }
    for (const b of this.boxes) {
      if (Math.abs(x - b.x) <= b.w / 2 && Math.abs(y - b.y) <= b.d / 2) h = Math.max(h, b.h);
    }
    return h;
  }

  isWater(x, y) {
    return this.surfaceHeight(x, y) === 0;
  }

  /** Returns the first obstacle hit (or null) for a drone sphere of radius r at p. */
  collides(p, r = 0.35) {
    const [x, y, z] = p;
    for (const b of this.boxes) {
      if (z < b.h - 0.05 && Math.abs(x - b.x) < b.w / 2 + r && Math.abs(y - b.y) < b.d / 2 + r) {
        // allow resting on the roof
        if (z >= b.h - 0.3) continue;
        return b;
      }
    }
    for (const c of this.cyls) {
      const hh = c.kind === 'tree' ? c.h : c.h;
      if (z < hh && Math.hypot(x - c.x, y - c.y) < c.r + r) return c;
    }
    return null;
  }

  /** 2D horizontal ray cast at height z. Returns distance (or maxRange). */
  raycast(ox, oy, z, ang, maxRange) {
    const dx = Math.cos(ang), dy = Math.sin(ang);
    let best = maxRange;
    for (const b of this.boxes) {
      if (z > b.h + 0.5) continue;
      const t = rayAabb(ox, oy, dx, dy, b.x - b.w / 2, b.y - b.d / 2, b.x + b.w / 2, b.y + b.d / 2);
      if (t !== null && t < best) best = t;
    }
    for (const c of this.cyls) {
      if (z > c.h + 0.5) continue;
      // tree canopy is wider than the trunk
      const r = c.kind === 'tree' ? c.r : c.r;
      const t = rayCircle(ox, oy, dx, dy, c.x, c.y, r);
      if (t !== null && t < best) best = t;
    }
    return best;
  }

  /** Distance along a ray to a no-fly-zone boundary (virtual obstacles from the geofence map). */
  raycastNfz(ox, oy, ang, maxRange, t) {
    const dx = Math.cos(ang), dy = Math.sin(ang);
    let best = maxRange;
    for (const z of this.nfz) {
      if (z.until <= t) continue;
      const tt = rayCircle(ox, oy, dx, dy, z.x, z.y, z.r);
      if (tt !== null && tt < best) best = tt;
    }
    return best;
  }

  activeNfz(t) { return this.nfz.filter((z) => z.until > t); }
}

function rayAabb(ox, oy, dx, dy, x0, y0, x1, y1) {
  let tmin = -Infinity, tmax = Infinity;
  if (Math.abs(dx) < 1e-9) { if (ox < x0 || ox > x1) return null; }
  else { let a = (x0 - ox) / dx, b = (x1 - ox) / dx; if (a > b) [a, b] = [b, a]; tmin = Math.max(tmin, a); tmax = Math.min(tmax, b); }
  if (Math.abs(dy) < 1e-9) { if (oy < y0 || oy > y1) return null; }
  else { let a = (y0 - oy) / dy, b = (y1 - oy) / dy; if (a > b) [a, b] = [b, a]; tmin = Math.max(tmin, a); tmax = Math.min(tmax, b); }
  if (tmax < Math.max(tmin, 0)) return null;
  return tmin >= 0 ? tmin : 0;
}

function rayCircle(ox, oy, dx, dy, cx, cy, r) {
  const fx = ox - cx, fy = oy - cy;
  const b = fx * dx + fy * dy;
  const c = fx * fx + fy * fy - r * r;
  if (c <= 0) return 0;
  const disc = b * b - c;
  if (disc < 0) return null;
  const t = -b - Math.sqrt(disc);
  return t >= 0 ? t : null;
}

// ---------------------------------------------------------------------------
// Wind: mean wind with power-law shear + Ornstein-Uhlenbeck turbulence + events
export class WindField {
  constructor(rng) {
    this.rng = rng;
    this.turb = [0, 0, 0];
    this.event = null; // {until, vec:[x,y,z]}
  }
  reset() { this.turb = [0, 0, 0]; this.event = null; }
  step(dt, params, t) {
    const sigma = params['env.gust'] * Math.max(1.5, params['env.wind_speed']) * 0.45;
    const tau = 2.5;
    for (let i = 0; i < 3; i++) {
      const s = i === 2 ? sigma * 0.35 : sigma;
      this.turb[i] += (-this.turb[i] / tau) * dt + s * Math.sqrt(2 * dt / tau) * gauss(this.rng);
    }
    if (this.event && this.event.until < t) this.event = null;
  }
  at(p, params, t) {
    const sp = params['env.wind_speed'];
    const from = (params['env.wind_dir'] * Math.PI) / 180;
    // meteorological "from" direction -> ENU vector the air moves toward
    const ex = -Math.sin(from), ey = -Math.cos(from);
    const z = Math.max(1, p[2]);
    const shear = Math.pow(z / 10, 0.16);
    const w = [ex * sp * shear + this.turb[0], ey * sp * shear + this.turb[1], this.turb[2]];
    if (this.event) {
      const k = Math.sin(Math.PI * Math.min(1, (t - this.event.start) / (this.event.until - this.event.start)));
      w[0] += this.event.vec[0] * k; w[1] += this.event.vec[1] * k; w[2] += this.event.vec[2] * k;
    }
    return w;
  }
}
