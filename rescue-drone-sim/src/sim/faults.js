// Real-life problem injector. Faults act on the simulated world/hardware only.
// The autonomy stack has to *detect* them through its own sensors and react.

import { HOME } from './world.js';

export const FAULTS = [
  { id: 'gust', label: 'Microburst / severe gust', icon: '🌪', weight: 3, desc: 'A sudden 8–14 m/s gust with downdraft lasting ~10 s.' },
  { id: 'gps_loss', label: 'GPS signal lost', icon: '📡', weight: 2, desc: 'Jamming or blockage removes the GNSS fix for 20–45 s.' },
  { id: 'gps_multipath', label: 'GPS multipath jump', icon: '〰', weight: 2, desc: 'Reflections off water and roofs shift the fix by 6–12 m.' },
  { id: 'compass', label: 'Compass interference', icon: '🧭', weight: 1.5, desc: 'Steel or power cables corrupt the heading by 50–90°, causing "toilet-bowling".' },
  { id: 'motor_degraded', label: 'Motor/ESC degradation', icon: '⚙', weight: 1, desc: 'One motor loses about 45% of its thrust (water ingress, bearing damage).' },
  { id: 'motor_failure', label: 'Motor failure', icon: '💥', weight: 0.4, desc: 'One motor stops. The quad spins and can only make a controlled descent.' },
  { id: 'battery_cell', label: 'Battery cell damage', icon: '🔋', weight: 1, desc: 'A weak cell: capacity −28%, resistance ×2.4, voltage sag.' },
  { id: 'comms_loss', label: 'Telemetry link lost', icon: '📶', weight: 2, desc: 'The 915 MHz link to the ground station drops for 20–40 s.' },
  { id: 'obstacle', label: 'Unmapped obstacle', icon: '🏗', weight: 2, desc: 'A crane or collapsed pylon that is not on the map appears in the flight path.' },
  { id: 'nfz', label: 'Temporary no-fly zone', icon: '🚁', weight: 1.5, desc: 'A rescue helicopter is operating. Keep out of a 30 m radius for 60 s.' },
  { id: 'bird', label: 'Bird strike', icon: '🐦', weight: 1, desc: 'An impact knocks the drone off course and may damage a prop.' },
  { id: 'rain_burst', label: 'Heavy rain cell', icon: '🌧', weight: 2, desc: 'A downpour degrades the camera, radio and LiDAR for about 45 s.' },
  { id: 'lens_fog', label: 'Lens fogging', icon: '🌫', weight: 1.5, desc: 'Condensation on the lens blurs the camera until the lens heater clears it.' },
];

export class FaultInjector {
  constructor(core, sim) {
    this.core = core;
    this.sim = sim;
    this.node = core.createNode('fault_injector');
    this.pub = this.node.createPublisher('/sim/fault_events', 'sim_msgs/msg/FaultEvent');
    this.active = [];   // {id,label,until,...}
    this.history = [];
    this.nextRandom = Infinity;
    this.node.createTimer(0.1, () => this.tick());
  }

  reset() { this.active = []; this.history = []; this.nextRandom = Infinity; }

  _scheduleRandom() {
    const mean = this.core.params['env.fault_rate'];
    this.nextRandom = this.core.now() + -Math.log(1 - this.sim.rng()) * mean + 8;
  }

  tick() {
    const t = this.core.now();
    const s = this.sim.s, f = this.sim.faults;
    for (const a of [...this.active]) {
      if (a.until !== null && a.until <= t) {
        this.active.splice(this.active.indexOf(a), 1);
        if (a.clear) a.clear();
        this.pub.publish({ stamp: this.core.stamp(), id: a.id, label: a.label, state: 'cleared' });
      }
    }
    // Condensation persists until the lens heater is switched on (then clears in ~4 s)
    if (f.lensFog > 0 && f.heater) f.lensFog = Math.max(0, f.lensFog - 0.025);

    const airborne = s.armed && !s.landed && !s.crashed;
    if (!this.core.params['env.random_faults'] || !airborne) { this.nextRandom = Infinity; return; }
    if (this.nextRandom === Infinity) this._scheduleRandom();
    if (t >= this.nextRandom) {
      this.inject(this._pickRandom(), true);
      this._scheduleRandom();
    }
  }

  _pickRandom() {
    const permanentDone = new Set(this.history.filter((h) => ['motor_failure', 'motor_degraded', 'battery_cell'].includes(h)));
    const pool = FAULTS.filter((f) => !permanentDone.has(f.id) && !this.active.find((a) => a.id === f.id));
    const total = pool.reduce((a, f) => a + f.weight, 0);
    let r = this.sim.rng() * total;
    for (const f of pool) { r -= f.weight; if (r <= 0) return f.id; }
    return pool[0]?.id || 'gust';
  }

  inject(id, random = false) {
    const def = FAULTS.find((f) => f.id === id);
    if (!def) return;
    const t = this.core.now();
    const sim = this.sim, s = sim.s, f = sim.faults, w = sim.world, rng = sim.rng;
    const entry = { id, label: def.label, icon: def.icon, start: t, until: null, detail: '' };
    const dur = (a, b) => a + rng() * (b - a);

    switch (id) {
      case 'gust': {
        const ang = rng() * Math.PI * 2, mag = dur(8, 14);
        const d = dur(7, 12);
        sim.wind.event = { start: t, until: t + d, vec: [Math.cos(ang) * mag, Math.sin(ang) * mag, -dur(1.5, 4)] };
        entry.until = t + d; entry.detail = `${mag.toFixed(1)} m/s`;
        break;
      }
      case 'gps_loss':
        f.gpsLost = true; entry.until = t + dur(20, 45);
        entry.clear = () => { f.gpsLost = false; };
        break;
      case 'gps_multipath': {
        const ang = rng() * Math.PI * 2, mag = dur(6, 12);
        f.gpsBias = [Math.cos(ang) * mag, Math.sin(ang) * mag];
        entry.until = t + dur(15, 30); entry.detail = `${mag.toFixed(1)} m offset`;
        entry.clear = () => { f.gpsBias = [0, 0]; };
        break;
      }
      case 'compass':
        f.compassErr = (rng() < 0.5 ? -1 : 1) * (dur(50, 90) * Math.PI) / 180; f.compassMitigated = false;
        entry.until = t + dur(35, 60); entry.detail = `${((f.compassErr * 180) / Math.PI).toFixed(0)}°`;
        entry.clear = () => { f.compassErr = 0; f.compassMitigated = false; };
        break;
      case 'motor_degraded': {
        const i = Math.floor(rng() * 4);
        s.motors[i] = Math.min(s.motors[i], 0.55); entry.detail = `motor ${i + 1}`;
        break;
      }
      case 'motor_failure': {
        const i = Math.floor(rng() * 4);
        s.motors[i] = 0; entry.detail = `motor ${i + 1}`;
        break;
      }
      case 'battery_cell':
        sim.battery.damageCell();
        break;
      case 'comms_loss':
        f.commsLost = true; entry.until = t + dur(20, 40);
        entry.clear = () => { f.commsLost = false; };
        break;
      case 'obstacle': {
        // Put an unmapped structure 25-35 m ahead of the drone (or toward its goal)
        let dir = [s.v[0], s.v[1]];
        let m = Math.hypot(dir[0], dir[1]);
        if (m < 0.5) { dir = [Math.cos(s.yaw), Math.sin(s.yaw)]; m = 1; }
        const dd = dur(22, 32);
        const x = s.p[0] + (dir[0] / m) * dd, y = s.p[1] + (dir[1] / m) * dd;
        if (Math.hypot(x - HOME[0], y - HOME[1]) < 20) return;
        w.cyls.push({ x, y, r: dur(1.5, 3), h: s.p[2] + dur(8, 20), kind: 'crane', name: 'Unmapped crane' });
        w.version++;
        break;
      }
      case 'nfz': {
        let dir = [s.v[0], s.v[1]];
        let m = Math.hypot(dir[0], dir[1]);
        if (m < 0.5) { dir = [1, 0]; m = 1; }
        const d = dur(45, 60);
        const z = { x: s.p[0] + (dir[0] / m) * d, y: s.p[1] + (dir[1] / m) * d, r: 30, until: t + 60, label: 'Helicopter ops' };
        if (Math.hypot(z.x - HOME[0], z.y - HOME[1]) < z.r + 15) { z.x += 50; }
        w.nfz.push(z); w.version++;
        entry.until = t + 60;
        // The ground station broadcasts the NFZ (NOTAM-style) as a geofence update
        this.core.publish('/gcs/geofence_update', { header: this.core.header(), zones: w.activeNfz(t).map((q) => ({ ...q })) });
        entry.clear = () => { w.version++; this.core.publish('/gcs/geofence_update', { header: this.core.header(), zones: w.activeNfz(this.core.now()) }); };
        break;
      }
      case 'bird': {
        const ang = rng() * Math.PI * 2;
        sim.applyImpulse([Math.cos(ang) * 14, Math.sin(ang) * 14, -4], 0.25);
        if (rng() < 0.5) { const i = Math.floor(rng() * 4); s.motors[i] = Math.min(s.motors[i], 0.65); entry.detail = `prop ${i + 1} chipped`; }
        break;
      }
      case 'rain_burst':
        f.rainBoost = 0.85; entry.until = t + dur(35, 55);
        entry.clear = () => { f.rainBoost = 0; };
        break;
      case 'lens_fog':
        f.lensFog = 0.85;
        break;
    }
    if (entry.until !== null) this.active.push(entry);
    this.history.push(id);
    this.pub.publish({ stamp: this.core.stamp(), id, label: def.label, icon: def.icon, state: 'injected', random, detail: entry.detail });
  }
}
