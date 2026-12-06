// state_estimator: per-axis Kalman filter (position, velocity) driven by IMU
// acceleration and corrected by GPS, barometer and optical flow.
//  - Innovation gating rejects GPS glitches (multipath); after a sustained glitch it resets.
//  - Without GPS it dead-reckons (position uncertainty grows) and uses optical flow if present.
//  - A GSF-style check compares IMU vs GPS-derived acceleration direction to detect a
//    corrupted compass, then switches the heading source (as in ArduPilot's EKF3 GSF).

// 3-state Kalman filter per axis: [position, velocity, accelerometer bias]
class KF1 {
  constructor() { this.set(0, 0, 25, 4); }
  set(p, v, pp = 4, vv = 1, b = this?.x?.[2] ?? 0, bb = 0.01) {
    this.x = [p, v, b];
    this.P = [[pp, 0, 0], [0, vv, 0], [0, 0, bb]];
  }
  predict(a, dt, q, qb = 0.004) {
    const [p, v, b] = this.x;
    const ac = a - b;
    this.x = [p + v * dt + 0.5 * ac * dt * dt, v + ac * dt, b];
    // F = [[1, dt, -dt²/2], [0, 1, -dt], [0, 0, 1]]
    const F = [[1, dt, -0.5 * dt * dt], [0, 1, -dt], [0, 0, 1]];
    const P = this.P;
    const FP = F.map((r) => [0, 1, 2].map((j) => r[0] * P[0][j] + r[1] * P[1][j] + r[2] * P[2][j]));
    const N = FP.map((r) => [0, 1, 2].map((j) => r[0] * F[j][0] + r[1] * F[j][1] + r[2] * F[j][2]));
    const q2 = q * q;
    N[0][0] += (q2 * dt ** 4) / 4; N[0][1] += (q2 * dt ** 3) / 2; N[1][0] += (q2 * dt ** 3) / 2; N[1][1] += q2 * dt * dt;
    N[2][2] += qb * qb * dt;
    this.P = N;
  }
  /** idx 0 = position, 1 = velocity. Returns normalised innovation squared. */
  nis(z, idx, R) { const y = z - this.x[idx]; return (y * y) / (this.P[idx][idx] + R); }
  update(z, idx, R) {
    const y = z - this.x[idx];
    const P = this.P;
    const S = P[idx][idx] + R;
    const K = [P[0][idx] / S, P[1][idx] / S, P[2][idx] / S];
    this.x = this.x.map((x, i) => x + K[i] * y);
    const r = P[idx].slice();
    this.P = P.map((row, i) => row.map((v, j) => v - K[i] * r[j]));
  }
}

export function createStateEstimator(core) {
  const node = core.createNode('state_estimator');
  const pubOdom = node.createPublisher('/drone/odom_est', 'nav_msgs/msg/Odometry');
  const pubHeading = node.createPublisher('/drone/heading_source', 'std_msgs/msg/String');
  let kx, ky, kz, st;

  function reset() {
    kx = new KF1(); ky = new KF1(); kz = new KF1();
    st = {
      init: false, lastGps: -1, gpsOk: false, glitch: false, glitchSince: 0, rejectCount: 0,
      lastImu: [0, 0, 0], yaw: 0, flowOk: false, lastFlow: -1,
      accSum: [0, 0], accN: 0, lastGpsVel: null, lastGpsT: 0,
      gsf: { dot: 0, cross: 0, energy: 0 }, headingOk: true, headingSource: 'compass', headingInnov: 0,
      deadReckonSince: null,
    };
  }
  reset();

  node.createSubscription('/drone/imu', 'sensor_msgs/msg/Imu', (m) => {
    st.lastImu = m.linear_acceleration;
    st.yaw = m.orientation_yaw;
    st.magYaw = m.mag_yaw;
    st.accSum[0] += m.linear_acceleration[0]; st.accSum[1] += m.linear_acceleration[1]; st.accN++;
  });

  node.createSubscription('/drone/gps/fix', 'sensor_msgs/msg/NavSatFix', (m) => {
    const t = node.now();
    if (!m.fix || !m.position) { st.gpsOk = false; return; }
    if (!st.init) {
      kx.set(m.position[0], 0, 4, 1, 0, 0.04); ky.set(m.position[1], 0, 4, 1, 0, 0.04); kz.set(m.position[2], 0, 4, 0.5, 0, 0.04);
      st.init = true;
    }
    const R = m.hacc * m.hacc;
    const wasLost = !st.gpsOk;
    st.gpsOk = true; st.lastGps = t;
    if (wasLost && st.deadReckonSince !== null) {
      // re-acquired after an outage: trust GPS again (EKF position reset)
      const nis = kx.nis(m.position[0], 0, R) + ky.nis(m.position[1], 0, R);
      if (nis > 9) { kx.set(m.position[0], kx.x[1], R, kx.P[1][1], kx.x[2], kx.P[2][2]); ky.set(m.position[1], ky.x[1], R, ky.P[1][1], ky.x[2], ky.P[2][2]); }
      st.deadReckonSince = null;
    }

    // Innovation gate (horizontal position)
    const nis = kx.nis(m.position[0], 0, R) + ky.nis(m.position[1], 0, R);
    if (nis > 30) {
      st.rejectCount++;
      if (!st.glitch) { st.glitch = true; st.glitchSince = t; }
      if (t - st.glitchSince > 4) {
        // persistent offset: accept the new solution (reset), like EKF glitch recovery
        kx.set(m.position[0], m.velocity[0], R, 0.5, kx.x[2], kx.P[2][2]); ky.set(m.position[1], m.velocity[1], R, 0.5, ky.x[2], ky.P[2][2]);
        st.glitch = false;
      }
    } else {
      if (st.glitch && t - st.glitchSince > 1.5) st.glitch = false;
      kx.update(m.position[0], 0, R); ky.update(m.position[1], 0, R);
      kx.update(m.velocity[0], 1, 0.15 ** 2); ky.update(m.velocity[1], 1, 0.15 ** 2);
      kz.update(m.position[2], 0, (m.hacc * 2.5) ** 2);
      kz.update(m.velocity[2], 1, 0.25 ** 2);
    }

    // GSF-style heading consistency: IMU accel (rotated with compass yaw) vs GPS accel
    // compared over >= 1 s windows: GPS-velocity differences are too noisy per fix
    if (st.lastGpsVel && t - st.lastGpsT < 0.95) return;
    if (st.lastGpsVel && st.accN > 0) {
      const dt = t - st.lastGpsT;
      if (dt > 0.9 && dt < 2.5) {
        const g = [(m.velocity[0] - st.lastGpsVel[0]) / dt, (m.velocity[1] - st.lastGpsVel[1]) / dt];
        const i = [st.accSum[0] / st.accN, st.accSum[1] / st.accN];
        const decay = Math.exp(-dt / 5);
        const w = Math.hypot(...i) > 0.5 ? 1 : 0; // need real manoeuvring to judge heading
        st.gsf.dot = st.gsf.dot * decay + w * (g[0] * i[0] + g[1] * i[1]);
        st.gsf.cross = st.gsf.cross * decay + w * (i[0] * g[1] - i[1] * g[0]);
        st.gsf.energy = st.gsf.energy * decay + w * Math.hypot(...g) * Math.hypot(...i);
        const ang = Math.atan2(st.gsf.cross, st.gsf.dot);
        st.headingInnov = (ang * 180) / Math.PI;
        if (st.gsf.energy > 3 && Math.abs(st.headingInnov) > 35 && st.headingSource === 'compass') {
          st.headingOk = false; st.headingSource = 'gsf';
          pubHeading.publish({ data: 'gsf', innov_deg: st.headingInnov });
          node.log('WARN', `Compass inconsistent with GPS (${st.headingInnov.toFixed(0)}°) - switching yaw source to GSF estimator`);
        }
        
      }
    }
    st.lastGpsVel = m.velocity.slice(0, 2); st.lastGpsT = t; st.accSum = [0, 0]; st.accN = 0;
  });

  node.createSubscription('/drone/baro', 'sensor_msgs/msg/FluidPressure', (m) => {
    if (!st.init) return;
    const R = core.params['sensors.baro_noise'] ** 2 + 0.05;
    kz.update(m.altitude, 0, R);
  });

  node.createSubscription('/drone/optical_flow', 'mavros_msgs/msg/OpticalFlowRad', (m) => {
    if (!st.init || !m.velocity) { st.flowOk = false; return; }
    st.flowOk = true; st.lastFlow = node.now();
    const R = m.sigma * m.sigma;
    kx.update(m.velocity[0], 1, R); ky.update(m.velocity[1], 1, R);
  });

  node.createTimer(0.01, (dt) => {
    if (!st.init) return;
    const t = node.now();
    if (t - st.lastGps > 0.8) st.gpsOk = false;
    if (t - st.lastFlow > 0.3) st.flowOk = false;
    if (!st.gpsOk && st.deadReckonSince === null) st.deadReckonSince = t;
    // While on the GSF yaw, keep checking the raw magnetometer; switch back once it agrees again.
    if (st.headingSource === 'gsf') {
      let d = st.magYaw - st.yaw; d = Math.atan2(Math.sin(d), Math.cos(d));
      if (Math.abs(d) < (10 * Math.PI) / 180) {
        if (st.magAgreeSince == null) st.magAgreeSince = t;
        if (t - st.magAgreeSince > 5) {
          st.headingSource = 'compass'; st.headingOk = true; st.gsf = { dot: 0, cross: 0, energy: 0 };
          pubHeading.publish({ data: 'compass' });
          node.log('INFO', 'Magnetometer consistent again - yaw source back to compass');
        }
      } else st.magAgreeSince = null;
    }
    const q = core.params['sensors.imu_noise'] * 1.5 + 0.05;
    kx.predict(st.lastImu[0], dt, q); ky.predict(st.lastImu[1], dt, q); kz.predict(st.lastImu[2], dt, q);
  });

  node.createTimer(0.02, () => {
    if (!st.init) return;
    pubOdom.publish({
      header: core.header('map'),
      position: [kx.x[0], ky.x[0], kz.x[0]],
      velocity: [kx.x[1], ky.x[1], kz.x[1]],
      yaw: st.yaw,
      pos_std: Math.sqrt(kx.P[0][0] + ky.P[0][0]),
      acc_bias: [kx.x[2], ky.x[2], kz.x[2]],
      vel_std: Math.sqrt(kx.P[1][1] + ky.P[1][1]),
      gps_ok: st.gpsOk, gps_glitch: st.glitch, flow_ok: st.flowOk,
      dead_reckoning: !st.gpsOk, dr_time: st.deadReckonSince === null ? 0 : node.now() - st.deadReckonSince,
      heading_ok: st.headingOk, heading_source: st.headingSource, heading_innov_deg: st.headingInnov,
    });
  });

  return { node, reset };
}
