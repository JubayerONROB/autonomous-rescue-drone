// "Gazebo" side of the simulation: true rigid-body state of the quadcopter, actuators,
// aerodynamics, battery and the sensor plugins that publish noisy data on ROS topics.
// Autonomy nodes never read this ground truth directly - only the topics.

import { Battery } from './battery.js';
import { World, WindField, HOME, WATER_LEVEL, gauss, mulberry32 } from './world.js';

const G = 9.81;
const MOTOR_ANG = [Math.PI / 4, (3 * Math.PI) / 4, (5 * Math.PI) / 4, (7 * Math.PI) / 4]; // X frame

const norm = (v) => Math.hypot(v[0], v[1], v[2]);

export class Simulator {
  constructor(core, seed = 7) {
    this.core = core;
    this.world = new World(seed);
    this.rng = mulberry32(seed * 977 + 3);
    this.wind = new WindField(this.rng);
    this.battery = new Battery();
    this.node = core.createNode('gazebo_sim');
    this.kits = [];
    this.lastCmd = null;
    this._initRos();
    this.reset();
  }

  get params() { return this.core.params; }

  reset() {
    const P = this.params;
    this.world.build();
    this.wind.reset();
    this.battery.reset(P);
    this.s = {
      p: [...HOME], v: [0, 0, 0], a: [0, 0, 0], b: [0, 0, 1], T: 0, yaw: Math.PI / 4,
      motors: [1, 1, 1, 1], armed: false, landed: true, crashed: false, crashReason: '', ditched: false,
      kitsDropped: 0, impulse: [0, 0, 0], impulseUntil: 0, power: 0, tilt: 0,
    };
    this.faults = {
      gpsLost: false, gpsBias: [0, 0], compassErr: 0, compassMitigated: false,
      commsLost: false, rainBoost: 0, lensFog: 0,
    };
    this.gpsErr = [0, 0, 0];
    this.accBias = [gauss(this.rng) * 0.03, gauss(this.rng) * 0.03, gauss(this.rng) * 0.03];
    this.baroDrift = 0;
    this.lastCmd = null;
    this.kits = [];
  }

  mass() {
    return this.params['airframe.mass'] - this.s.kitsDropped * this.params['mission.kit_mass'];
  }

  rho() { return 101325 / (287.05 * (this.params['env.temperature'] + 273.15)); }

  rain() { return Math.min(1, this.params['env.rain'] + this.faults.rainBoost); }

  _initRos() {
    const n = this.node;
    const P = (k) => this.params[k];
    this.pub = {
      imu: n.createPublisher('/drone/imu', 'sensor_msgs/msg/Imu'),
      gps: n.createPublisher('/drone/gps/fix', 'sensor_msgs/msg/NavSatFix'),
      baro: n.createPublisher('/drone/baro', 'sensor_msgs/msg/FluidPressure'),
      flow: n.createPublisher('/drone/optical_flow', 'mavros_msgs/msg/OpticalFlowRad'),
      scan: n.createPublisher('/drone/scan', 'sensor_msgs/msg/LaserScan'),
      esc: n.createPublisher('/drone/esc_telemetry', 'mavros_msgs/msg/ESCTelemetry'),
      bat: n.createPublisher('/drone/battery', 'sensor_msgs/msg/BatteryState'),
      cam: n.createPublisher('/camera/image_meta', 'sim_msgs/msg/CameraFrame'),
      radio: n.createPublisher('/drone/radio_status', 'mavros_msgs/msg/RadioStatus'),
      truth: n.createPublisher('/sim/ground_truth', 'nav_msgs/msg/Odometry'),
      wind: n.createPublisher('/sim/wind', 'geometry_msgs/msg/Vector3Stamped'),
    };

    n.createSubscription('/drone/actuator_cmd', 'sim_msgs/msg/ThrustVector', (m) => { this.lastCmd = m; });
    n.createSubscription('/drone/heading_source', 'std_msgs/msg/String', (m) => { this.faults.compassMitigated = m.data === 'gsf'; });
    n.createSubscription('/camera/lens_heater', 'std_msgs/msg/Bool', (m) => { this.faults.heater = !!m.data; });
    n.createSubscription('/payload/release', 'std_msgs/msg/Empty', () => this.releaseKit());

    // Physics at 100 Hz
    n.createTimer(0.01, (dt) => this.step(dt));
    n.createTimer(0.01, () => this.pubImu());
    this.gpsTimer = n.createTimer(1 / P('sensors.gps_rate'), () => this.pubGps());
    n.createTimer(0.05, () => this.pubBaro());
    n.createTimer(0.05, () => this.pubFlow());
    n.createTimer(0.05, () => this.pubScan());
    n.createTimer(0.1, () => this.pubEsc());
    n.createTimer(0.1, () => this.pubBattery());
    this.camTimer = n.createTimer(1 / P('perception.fps'), () => this.pubCamera());
    n.createTimer(0.2, () => this.pubRadio());
    n.createTimer(1 / 30, () => this.pubTruth());
    n.createTimer(0.1, () => this.pub.wind.publish({ header: this.core.header(), vector: this.windAtDrone }));

    this.core.onParam((k, v) => {
      if (k === 'sensors.gps_rate') this.gpsTimer.period = 1 / v;
      if (k === 'perception.fps') this.camTimer.period = 1 / v;
    });
  }

  // ------------------------------------------------------------------ physics
  step(dt) {
    const s = this.s, P = this.params, t = this.core.now();
    this.wind.step(dt, P, t);
    const w = this.wind.at(s.p, P, t);
    this.windAtDrone = w;

    if (s.crashed) { this.battery.step(P['airframe.avionics_power'], dt); return; }

    const m = this.mass();
    const cmd = this.lastCmd;
    s.armed = !!(cmd && cmd.armed);
    const Tmax = P['airframe.motor_max_thrust'];
    const healthSum = s.motors.reduce((a, b) => a + b, 0);
    const failed = s.motors.some((h) => h < 0.05);
    let Tavail = healthSum * Tmax * (failed ? 0.8 : 1);
    if (this.battery.brownout) Tavail = 0;

    // Desired thrust vector from the flight controller (world frame), rotated by the
    // heading error a disturbed compass introduces (controller thinks it faces elsewhere).
    let Fd = cmd && s.armed ? cmd.thrust.slice() : [0, 0, 0];
    const hErr = this.faults.compassErr * (this.faults.compassMitigated ? 0.06 : 1);
    if (hErr) {
      const c = Math.cos(hErr), sn = Math.sin(hErr);
      Fd = [c * Fd[0] - sn * Fd[1], sn * Fd[0] + c * Fd[1], Fd[2]];
    }
    const Fmag = norm(Fd);
    let bd = Fmag > 1e-6 ? [Fd[0] / Fmag, Fd[1] / Fmag, Fd[2] / Fmag] : [0, 0, 1];

    // Motor asymmetry produces a torque the attitude loop must fight with what is left.
    const minH = Math.min(...s.motors);
    if (minH < 0.999) {
      let ix = 0, iy = 0;
      s.motors.forEach((h, i) => { const a = MOTOR_ANG[i] + s.yaw; ix += (1 - h) * Math.cos(a); iy += (1 - h) * Math.sin(a); });
      const authority = Math.max(0, Math.min(1, (Tavail - s.T) / (0.25 * Tavail + 1e-6)));
      const k = (failed ? 0.12 : 0.05) * (1.2 - authority);
      bd = [bd[0] + ix * k + (failed ? gauss(this.rng) * 0.04 : 0), bd[1] + iy * k + (failed ? gauss(this.rng) * 0.04 : 0), bd[2]];
      const nb = norm(bd); bd = bd.map((x) => x / nb);
    }

    // Inner attitude loop: first-order response of the thrust axis
    const tau = P['airframe.attitude_tau'] * (1 + 1.5 * (1 - minH));
    const k = Math.min(1, dt / tau);
    s.b = s.b.map((x, i) => x + (bd[i] - x) * k);
    const nb = norm(s.b); s.b = s.b.map((x) => x / nb);
    s.tilt = Math.acos(Math.max(-1, Math.min(1, s.b[2])));

    // Motor spool dynamics
    const Tcmd = Math.min(Fmag, Tavail);
    s.T += (Tcmd - s.T) * Math.min(1, dt / 0.05);

    // Aerodynamic drag on air-relative velocity
    const vr = [s.v[0] - w[0], s.v[1] - w[1], s.v[2] - w[2]];
    const vrm = norm(vr);
    const cq = 0.5 * this.rho() * P['airframe.drag_area'] * (1 + 0.25 * this.rain());
    const Fdrag = vr.map((x) => -cq * vrm * x - 0.04 * x);

    let a = [
      (s.T * s.b[0] + Fdrag[0]) / m,
      (s.T * s.b[1] + Fdrag[1]) / m,
      (s.T * s.b[2] + Fdrag[2]) / m - G,
    ];
    if (t < s.impulseUntil) a = a.map((x, i) => x + s.impulse[i]);

    // Ground / roof contact
    const hs = this.world.surfaceHeight(s.p[0], s.p[1]);
    if (s.landed) {
      if (a[2] <= 0.05 || !s.armed) { a = [0, 0, 0]; s.v = [0, 0, 0]; }
      else s.landed = false;
    }
    s.a = a;
    for (let i = 0; i < 3; i++) { s.v[i] += a[i] * dt; s.p[i] += s.v[i] * dt; }

    const ground = Math.max(hs, WATER_LEVEL);
    if (s.p[2] <= ground && !s.landed) {
      const vz = s.v[2], vh = Math.hypot(s.v[0], s.v[1]);
      s.p[2] = ground;
      if (vz < -3.5 || vh > 3) { this.crash(`hard impact (${(-vz).toFixed(1)} m/s vertical, ${vh.toFixed(1)} m/s horizontal)`); }
      else if (this.world.isWater(s.p[0], s.p[1])) { s.ditched = true; this.crash('ditched in flood water'); }
      else { s.landed = true; s.v = [0, 0, 0]; }
    }

    // Collision with obstacles
    const hit = this.world.collides(s.p, 0.35);
    if (hit) this.crash(`collision with ${hit.name || hit.kind}`);

    // Yaw: follow setpoint (rate-limited) or spin if a motor is gone
    if (failed && !s.landed) s.yaw += 9 * dt;
    else if (cmd && s.armed && !s.landed) {
      let e = wrap(cmd.yaw - s.yaw);
      s.yaw += Math.max(-1.6 * dt, Math.min(1.6 * dt, e));
    }

    // Electrical power: momentum theory per active rotor + parasitic + avionics
    const nAct = s.motors.filter((h) => h > 0.05).length || 1;
    const Rp = (P['airframe.prop_diameter'] * 0.0254) / 2;
    const A = Math.PI * Rp * Rp;
    const Ti = s.T / nAct;
    const meanH = healthSum / 4;
    const Pind = s.armed ? (nAct * Math.pow(Ti, 1.5)) / Math.sqrt(2 * this.rho() * A) / (0.62 * 0.78) / (0.75 + 0.25 * meanH) : 0;
    const Ppar = Math.abs(Fdrag[0] * vr[0] + Fdrag[1] * vr[1] + Fdrag[2] * vr[2]) / 0.7;
    const Pidle = s.armed ? 12 : 0;
    s.power = Pind + (s.armed ? Ppar : 0) + Pidle + P['airframe.avionics_power'];
    this.battery.step(s.power, dt);

    // Falling aid kits
    for (const kit of this.kits) {
      if (kit.landed) continue;
      kit.v[2] -= G * dt; kit.v = kit.v.map((x, i) => (i < 2 ? x + (w[i] - x) * 0.3 * dt : x));
      for (let i = 0; i < 3; i++) kit.p[i] += kit.v[i] * dt;
      const gz = Math.max(this.world.surfaceHeight(kit.p[0], kit.p[1]), WATER_LEVEL);
      if (kit.p[2] <= gz) {
        kit.p[2] = gz; kit.landed = true;
        for (const sv of this.world.survivors) {
          if (Math.hypot(sv.x - kit.p[0], sv.y - kit.p[1]) < 4) sv.aided = true;
        }
      }
    }
  }

  crash(reason) {
    if (this.s.crashed) return;
    this.s.crashed = true; this.s.crashReason = reason; this.s.T = 0; this.s.v = [0, 0, 0]; this.s.armed = false;
    this.node.log('FATAL', `Vehicle lost: ${reason}`);
  }

  releaseKit() {
    const P = this.params;
    if (this.s.kitsDropped >= P['mission.aid_kits']) return false;
    this.s.kitsDropped++;
    this.kits.push({ p: [...this.s.p.slice(0, 2), this.s.p[2] - 0.3], v: [...this.s.v], landed: false });
    return true;
  }

  applyImpulse(vec, duration) {
    this.s.impulse = vec; this.s.impulseUntil = this.core.now() + duration;
  }

  // ------------------------------------------------------------------ sensors
  pubImu() {
    const s = this.s, n = this.params['sensors.imu_noise'];
    const vib = s.armed ? 1 + (1 - Math.min(...s.motors)) * 4 : 0.3;
    this.accBias = this.accBias.map((b) => b + gauss(this.rng) * 0.0004);
    this.pub.imu.publish({
      header: this.core.header('base_link'),
      // AHRS rotates body accel to the map frame with its (possibly wrong) heading
      linear_acceleration: rotZ(s.a, -this.faults.compassErr * (this.faults.compassMitigated ? 0.06 : 1)).map((x, i) => x + this.accBias[i] + gauss(this.rng) * n * vib),
      angular_velocity: [0, 0, 0],
      orientation_yaw: s.yaw + this.faults.compassErr * (this.faults.compassMitigated ? 0.06 : 1),
      mag_yaw: s.yaw + this.faults.compassErr + gauss(this.rng) * 0.02,
    });
  }

  pubGps() {
    const s = this.s, P = this.params, f = this.faults;
    const sigma = P['sensors.gps_noise'] * (1 + 0.5 * this.rain());
    const dt = 1 / P['sensors.gps_rate'];
    const beta = Math.exp(-dt / 8);
    for (let i = 0; i < 3; i++) {
      const sg = i === 2 ? sigma * 1.8 : sigma;
      this.gpsErr[i] = beta * this.gpsErr[i] + Math.sqrt(1 - beta * beta) * sg * gauss(this.rng);
    }
    const fix = !f.gpsLost;
    const pos = [
      s.p[0] + this.gpsErr[0] + f.gpsBias[0] + gauss(this.rng) * 0.15,
      s.p[1] + this.gpsErr[1] + f.gpsBias[1] + gauss(this.rng) * 0.15,
      s.p[2] + this.gpsErr[2],
    ];
    const vel = s.v.map((x) => x + gauss(this.rng) * 0.12);
    const lat0 = P['env.home_lat'], lon0 = P['env.home_lon'];
    const latitude = lat0 + (pos[1] - HOME[1]) / 111320;
    const longitude = lon0 + (pos[0] - HOME[0]) / (111320 * Math.cos((lat0 * Math.PI) / 180));
    const biasMag = Math.hypot(f.gpsBias[0], f.gpsBias[1]);
    this.pub.gps.publish({
      header: this.core.header('gps'), fix, satellites: fix ? Math.round(15 - 3 * this.rain() - (biasMag > 0 ? 6 : 0)) : 2,
      hacc: fix ? sigma * (biasMag > 0 ? 1.2 : 1) : 99, latitude, longitude, altitude: pos[2] + 12,
      position: fix ? pos : null, velocity: fix ? vel : null,
    });
  }

  pubBaro() {
    this.baroDrift += gauss(this.rng) * 0.004;
    const z = this.s.p[2] + this.baroDrift + gauss(this.rng) * this.params['sensors.baro_noise'];
    this.pub.baro.publish({ header: this.core.header('baro'), altitude: z });
  }

  pubFlow() {
    const P = this.params, s = this.s;
    if (!P['sensors.optical_flow']) return;
    const agl = s.p[2] - this.world.surfaceHeight(s.p[0], s.p[1]);
    const overWater = this.world.isWater(s.p[0], s.p[1]);
    let quality = (overWater ? 0.45 : 1) * Math.max(0.1, P['env.daylight']) * (1 - 0.5 * this.rain());
    if (agl > 45) quality *= 0.3;
    const sd = 0.05 + 0.012 * agl + (1 - quality) * 0.4;
    this.pub.flow.publish({
      header: this.core.header('flow'), quality,
      velocity: quality > 0.3 ? [s.v[0] + gauss(this.rng) * sd, s.v[1] + gauss(this.rng) * sd] : null,
      sigma: sd,
    });
  }

  pubScan() {
    const P = this.params, s = this.s;
    if (!P['sensors.lidar']) return;
    const N = 72, maxR = P['sensors.lidar_range'] * (1 - 0.35 * this.rain());
    const ranges = new Array(N);
    for (let i = 0; i < N; i++) {
      const ang = (i / N) * 2 * Math.PI;
      const r = this.world.raycast(s.p[0], s.p[1], s.p[2], ang, maxR);
      ranges[i] = r >= maxR ? Infinity : Math.max(0.1, r + gauss(this.rng) * 0.03);
    }
    // NB: angles are in the map frame (sensor on a yaw-stabilised mount) for simplicity.
    this.pub.scan.publish({ header: this.core.header('map'), angle_min: 0, angle_increment: (2 * Math.PI) / N, range_max: maxR, ranges });
  }

  pubEsc() {
    const s = this.s, P = this.params;
    const per = s.T / 4;
    const rpm = s.motors.map((h) => {
      const cmdFrac = Math.sqrt(Math.max(0, per / P['airframe.motor_max_thrust']));
      return { rpm_cmd: s.armed ? 9500 * cmdFrac + 1200 : 0, rpm: s.armed ? (9500 * cmdFrac + 1200) * Math.sqrt(Math.max(h, 0)) * (1 + gauss(this.rng) * 0.01) : 0, temp: 40 + 30 * (1 - h) };
    });
    this.pub.esc.publish({ header: this.core.header(), esc: rpm });
  }

  pubBattery() {
    const b = this.battery;
    this.pub.bat.publish({
      header: this.core.header(), voltage: b.voltage, current: b.current, power: b.power,
      percentage: Math.max(0, b.soc()), remaining_ah: Math.max(0, b.capacityAh() - b.usedAh), capacity_ah: b.capacityAh(),
      remaining_wh: b.remainingWh(), cells: b.cells, cell_voltage: b.voltage / b.cells, health: b.damage.capFactor < 1 ? 'damaged' : 'ok',
    });
  }

  /** Camera plugin: what's inside the down-looking frame plus image-quality factors. */
  pubCamera() {
    const P = this.params, s = this.s;
    const hfov = (P['perception.hfov'] * Math.PI) / 180;
    const W = P['perception.image_width'], H = Math.round(W * 0.75);
    const vfov = 2 * Math.atan(Math.tan(hfov / 2) * 0.75);
    const targets = [];
    const halfW = (z) => z * Math.tan(hfov / 2), halfH = (z) => z * Math.tan(vfov / 2);
    if (!s.crashed) {
      const objs = [
        ...this.world.survivors.map((o) => ({ o, kind: 'person', occlusion: o.occlusion, likeness: 1 })),
        ...this.world.decoys.map((o) => ({ o, kind: 'clutter', occlusion: 0, likeness: o.likeness })),
      ];
      for (const { o, kind, occlusion, likeness } of objs) {
        const dz = s.p[2] - o.z;
        if (dz < 1) continue;
        // camera on a gimbal, image x axis aligned with east
        const ex = o.x - s.p[0], ny = o.y - s.p[1];
        if (Math.abs(ex) > halfW(dz) || Math.abs(ny) > halfH(dz)) continue;
        const gsd = (2 * halfW(dz)) / W; // metres per pixel
        // "image content" handed to the detector emulator: apparent size, occlusion, how human-like
        targets.push({ gt_id: o.id, kind, u: W / 2 + ex / gsd, v: H / 2 - ny / gsd, size_px: 0.6 / gsd, occlusion, likeness });
      }
    }
    const speed = Math.hypot(s.v[0], s.v[1]);
    const agl = Math.max(1, s.p[2]);
    // auto-exposure: ~4 ms in daylight, much longer at dusk/night -> motion blur
    const exposure = 0.004 / Math.max(0.08, P['env.daylight'] * (1 - 0.4 * this.rain()));
    const blurPx = (speed * exposure) / ((2 * agl * Math.tan(hfov / 2)) / W);
    this.pub.cam.publish({
      header: this.core.header('camera'), width: W, height: H, targets,
      light: P['env.daylight'], rain: this.rain(), lens_fog: this.faults.lensFog, blur_px: blurPx,
      footprint: [2 * halfW(agl), 2 * halfH(agl)],
    });
  }

  pubRadio() {
    const P = this.params, s = this.s;
    const d = Math.hypot(s.p[0] - HOME[0], s.p[1] - HOME[1], s.p[2]);
    const range = P['env.gcs_range'] * (1 - 0.35 * this.rain());
    // Low altitude in a cluttered village -> Fresnel zone obstruction
    const obstruction = s.p[2] < 8 ? 0.35 : 0;
    let q = 1 - Math.pow(d / range, 2) - obstruction + gauss(this.rng) * 0.04;
    if (this.faults.commsLost) q = 0;
    q = Math.max(0, Math.min(1, q));
    this.pub.radio.publish({ header: this.core.header(), quality: q, rssi: Math.round(-50 - 60 * (1 - q)), distance: d });
  }

  pubTruth() {
    const s = this.s;
    this.pub.truth.publish({
      header: this.core.header(), position: [...s.p], velocity: [...s.v], yaw: s.yaw, b: [...s.b], tilt: s.tilt,
      thrust: s.T, motors: [...s.motors], armed: s.armed, landed: s.landed, crashed: s.crashed, crash_reason: s.crashReason,
      mass: this.mass(), power: s.power, wind: this.windAtDrone || [0, 0, 0],
    });
  }
}

function rotZ(v, a) {
  const c = Math.cos(a), s = Math.sin(a);
  return [c * v[0] - s * v[1], s * v[0] + c * v[1], v[2]];
}

export function wrap(a) {
  while (a > Math.PI) a -= 2 * Math.PI;
  while (a < -Math.PI) a += 2 * Math.PI;
  return a;
}
