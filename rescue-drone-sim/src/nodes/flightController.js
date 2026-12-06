// flight_controller: cascaded position -> velocity (PID) -> thrust-vector controller,
// running on the *estimated* state. Also: tilt/thrust saturation flags, land detector,
// and a wind estimator (inverts the drag model from the steady-state thrust tilt).

const G = 9.81;
const clamp = (x, a, b) => Math.max(a, Math.min(b, x));

export function createFlightController(core) {
  const node = core.createNode('flight_controller');
  const pubAct = node.createPublisher('/drone/actuator_cmd', 'sim_msgs/msg/ThrustVector');
  const pubStatus = node.createPublisher('/fc/status', 'sim_msgs/msg/FcStatus');
  let st;

  function reset() {
    st = {
      est: null, sp: { mode: 'idle' }, avoid: null, I: [0, 0, 0], prevE: [0, 0, 0],
      kits: 0, tiltSat: false, thrustSat: false, landedSince: null, landed: true,
      windLp: [0, 0], aLp: [0, 0], prevV: null, yawSp: Math.PI / 4, velSp: [0, 0, 0], F: [0, 0, 0],
    };
  }
  reset();

  node.createSubscription('/drone/odom_est', 'nav_msgs/msg/Odometry', (m) => { st.est = m; });
  node.createSubscription('/fc/setpoint', 'sim_msgs/msg/Setpoint', (m) => {
    if (m.mode !== st.sp.mode && m.mode === 'takeoff') { st.I = [0, 0, 0]; st.landedSince = null; }
    st.sp = m;
  });
  node.createSubscription('/avoid/cmd', 'sim_msgs/msg/AvoidCmd', (m) => { st.avoid = m; });
  node.createSubscription('/payload/release', 'std_msgs/msg/Empty', () => { st.kits++; });

  node.createTimer(0.01, (dt) => {
    const P = core.params, e = st.est, sp = st.sp;
    if (!e || sp.mode === 'idle') {
      st.I = [0, 0, 0]; st.landed = true;
      pubAct.publish({ armed: false, thrust: [0, 0, 0], yaw: st.yawSp });
      return;
    }
    const mass = P['airframe.mass'] - st.kits * P['mission.kit_mass'];
    const vmax = Math.min(P['control.max_speed'], sp.speed ?? Infinity);

    // ---- outer loop: velocity setpoint
    let vsp = [0, 0, 0];
    if (sp.mode === 'vel') {
      vsp = sp.vel.slice();
    } else {
      const tgt = sp.pos || e.position;
      const kp = P['control.pos_kp'];
      vsp[0] = kp * (tgt[0] - e.position[0]);
      vsp[1] = kp * (tgt[1] - e.position[1]);
      const h = Math.hypot(vsp[0], vsp[1]);
      if (h > vmax) { vsp[0] *= vmax / h; vsp[1] *= vmax / h; }
      vsp[2] = P['control.alt_kp'] * (tgt[2] - e.position[2]);
      if (sp.mode === 'land') {
        const agl = e.position[2] - (sp.ground ?? 0);
        vsp[2] = agl > 6 ? -P['control.max_descent'] : -Math.min(0.6, P['control.max_descent']);
      }
    }
    if (st.avoid && st.avoid.active && sp.mode === 'pos') {
      // if the detour also needs a climb (canopy), creep horizontally until we are above it
      const k = sp.pos && sp.pos[2] - e.position[2] > 2 ? 0.3 : 1;
      vsp[0] = st.avoid.vel[0] * k; vsp[1] = st.avoid.vel[1] * k;
      vsp[2] = Math.max(vsp[2], st.avoid.vz || 0);
    }
    vsp[2] = clamp(vsp[2], -P['control.max_descent'], P['control.max_climb']);
    st.velSp = vsp;

    // ---- velocity PID -> acceleration
    const kp = P['control.vel_kp'], ki = P['control.vel_ki'], kd = P['control.vel_kd'];
    const a = [0, 0, 0];
    for (let i = 0; i < 3; i++) {
      const err = vsp[i] - e.velocity[i];
      const kpi = i === 2 ? 3.0 : kp, kii = i === 2 ? 1.2 : ki;
      const d = (err - st.prevE[i]) / dt; st.prevE[i] = err;
      const sat = i === 2 ? st.thrustSat : st.tiltSat;
      if (!sat || Math.sign(err) !== Math.sign(st.I[i])) st.I[i] += err * dt;
      const ilim = (i === 2 ? 4 : 5) / Math.max(kii, 0.05);
      st.I[i] = clamp(st.I[i], -ilim, ilim);
      a[i] = kpi * err + kii * st.I[i] + (i === 2 ? 0 : kd * clamp(d, -30, 30));
    }

    // ---- thrust vector with tilt and thrust limits (vertical has priority)
    const F = [mass * a[0], mass * a[1], mass * (a[2] + G)];
    F[2] = Math.max(F[2], 0.15 * mass * G);
    const maxTilt = (P['airframe.max_tilt'] * Math.PI) / 180;
    const hmax = F[2] * Math.tan(maxTilt);
    const hmag = Math.hypot(F[0], F[1]);
    st.tiltSat = hmag > hmax;
    if (st.tiltSat) { F[0] *= hmax / hmag; F[1] *= hmax / hmag; }
    const Tlim = 4 * P['airframe.motor_max_thrust'] * 0.95;
    st.thrustSat = Math.hypot(...F) > Tlim;
    if (st.thrustSat) {
      F[2] = Math.min(F[2], Tlim);
      const hroom = Math.sqrt(Math.max(0, Tlim * Tlim - F[2] * F[2]));
      const hm = Math.hypot(F[0], F[1]);
      if (hm > hroom) { F[0] *= hroom / hm; F[1] *= hroom / hm; }
    }
    st.F = F;

    // ---- yaw: face direction of travel
    const vh = Math.hypot(e.velocity[0], e.velocity[1]);
    if (vh > 1.2 && sp.mode !== 'land') st.yawSp = Math.atan2(e.velocity[1], e.velocity[0]);

    // ---- land detector: commanded down but not descending, near ground
    if (sp.mode === 'land') {
      const agl = e.position[2] - (sp.ground ?? 0);
      if (e.velocity[2] > -0.15 && agl < 2.5) {
        if (st.landedSince === null) st.landedSince = node.now();
        if (node.now() - st.landedSince > 1.5) st.landed = true;
      } else st.landedSince = null;
    } else { st.landed = false; st.landedSince = null; }

    // ---- wind estimate (steady-state drag balance), only in steady airborne flight
    if (st.prevV) {
      for (let i = 0; i < 2; i++) {
        const acc = (e.velocity[i] - st.prevV[i]) / dt;
        st.aLp[i] += (acc - st.aLp[i]) * 0.05;
      }
    }
    st.prevV = e.velocity.slice();
    const steady = Math.hypot(st.aLp[0], st.aLp[1]) < 0.4 && !['land', 'takeoff'].includes(sp.mode);
    if (steady) {
      const fx = F[0] - mass * st.aLp[0], fy = F[1] - mass * st.aLp[1];
      const cq = 0.5 * 1.18 * P['airframe.drag_area'];
      const fm = Math.hypot(fx, fy);
      // solve cq*v^2 + 0.04*v = f for the air-relative speed
      const vr = (-0.04 + Math.sqrt(0.0016 + 4 * cq * fm)) / (2 * cq);
      const vrx = fm > 1e-3 ? (fx / fm) * vr : 0, vry = fm > 1e-3 ? (fy / fm) * vr : 0;
      const w = [e.velocity[0] - vrx, e.velocity[1] - vry];
      st.windLp[0] += (w[0] - st.windLp[0]) * 0.003;
      st.windLp[1] += (w[1] - st.windLp[1]) * 0.003;
    }

    const cut = st.landed && sp.mode === 'land';
    pubAct.publish({ armed: !cut, thrust: cut ? [0, 0, 0] : F, yaw: st.yawSp });
  });

  node.createTimer(0.1, () => {
    pubStatus.publish({
      header: core.header(), mode: st.sp.mode, tilt_saturated: st.tiltSat, thrust_saturated: st.thrustSat,
      landed: st.landed, wind_est: st.windLp.slice(), wind_speed: Math.hypot(...st.windLp), vel_sp: st.velSp,
    });
  });

  return { node, reset };
}
