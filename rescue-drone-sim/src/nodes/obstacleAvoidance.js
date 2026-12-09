// obstacle_avoidance: Vector-Field-Histogram style local planner.
// Inputs: /drone/scan (LiDAR, if fitted), geofence no-fly zones (virtual obstacles),
// current setpoint goal. Output: /avoid/cmd velocity override for the flight controller.

export function createObstacleAvoidance(core) {
  const node = core.createNode('obstacle_avoidance');
  const pub = node.createPublisher('/avoid/cmd', 'sim_msgs/msg/AvoidCmd');
  let st;
  function reset() { st = { scan: null, est: null, sp: null, zones: [], prevAng: null, active: false, since: 0 }; }
  reset();

  node.createSubscription('/drone/scan', 'sensor_msgs/msg/LaserScan', (m) => { st.scan = m; st.scanT = node.now(); });
  node.createSubscription('/drone/odom_est', 'nav_msgs/msg/Odometry', (m) => { st.est = m; });
  node.createSubscription('/fc/setpoint', 'sim_msgs/msg/Setpoint', (m) => { st.sp = m; });
  node.createSubscription('/gcs/geofence_update', 'sim_msgs/msg/Geofence', (m) => { st.zones = m.zones; });

  const N = 72;
  const angOf = (i) => (i / N) * 2 * Math.PI;
  const wrap = (a) => Math.atan2(Math.sin(a), Math.cos(a));

  node.createTimer(0.05, () => {
    const P = core.params, e = st.est, sp = st.sp;
    const out = { header: core.header(), active: false, vel: [0, 0], vz: 0, reason: '', min_range: Infinity, ranges: null };
    if (!e || !sp || sp.mode !== 'pos' || !sp.pos) { st.active = false; pub.publish(out); return; }

    const t = node.now();
    const lidar = P['sensors.lidar'] && st.scan && t - st.scanT < 0.3;
    const ranges = new Array(N).fill(Infinity);
    if (lidar) for (let i = 0; i < N; i++) ranges[i] = st.scan.ranges[i];
    // virtual obstacles: no-fly zones (with 6 m buffer)
    for (const z of st.zones) {
      if (z.until <= t) continue;
      for (let i = 0; i < N; i++) {
        const a = angOf(i), dx = Math.cos(a), dy = Math.sin(a);
        const fx = e.position[0] - z.x, fy = e.position[1] - z.y, r = z.r + 6;
        const b = fx * dx + fy * dy, c = fx * fx + fy * fy - r * r;
        if (c <= 0) { // inside: everything except "outward" is blocked
          const out = Math.atan2(fy, fx);
          if (Math.abs(wrap(a - out)) > Math.PI / 3) ranges[i] = Math.min(ranges[i], 0.5);
          continue;
        }
        const disc = b * b - c;
        if (disc >= 0) { const tt = -b - Math.sqrt(disc); if (tt >= 0) ranges[i] = Math.min(ranges[i], tt); }
      }
    }
    out.ranges = ranges;
    out.min_range = Math.min(...ranges);

    const gx = sp.pos[0] - e.position[0], gy = sp.pos[1] - e.position[1];
    const gd = Math.hypot(gx, gy);
    const repel = (vel) => {
      for (let i = 0; i < N; i++) {
        if (ranges[i] < 3.5) {
          const a = angOf(i), k = (3.5 - ranges[i]) * 1.2;
          vel[0] -= Math.cos(a) * k; vel[1] -= Math.sin(a) * k;
        }
      }
      return vel;
    };
    if (gd < 1.5) {
      if (out.min_range < 3.5) { out.active = true; out.vel = repel([0, 0]); out.reason = 'too close - backing off'; }
      st.active = false; pub.publish(out); return;
    }
    const ga = Math.atan2(gy, gx);
    const speed = Math.min(P['control.max_speed'], sp.speed ?? 99);
    const safe = 5 + speed * 1.1;
    const look = Math.min(gd, safe * 1.6);

    const clearAt = (a, dist, halfWidthDeg = 18) => {
      for (let i = 0; i < N; i++) {
        const d = Math.abs(wrap(angOf(i) - a));
        if (d <= (halfWidthDeg * Math.PI) / 180 && ranges[i] < dist) return false;
      }
      return true;
    };

    if (clearAt(ga, look) && out.min_range > 3.5) {
      if (st.active) node.log('INFO', 'Path clear - resuming direct track to waypoint');
      st.active = false; st.prevAng = null;
      pub.publish(out); return;
    }

    // choose the clear heading closest to the goal (with hysteresis on the previous choice)
    let best = null, bestCost = Infinity;
    for (let k = 0; k < 72; k++) {
      const a = (k / 72) * 2 * Math.PI;
      if (!clearAt(a, safe * 1.2, 20)) continue;
      let cost = Math.abs(wrap(a - ga));
      if (st.prevAng !== null) cost += 0.35 * Math.abs(wrap(a - st.prevAng));
      if (cost < bestCost) { bestCost = cost; best = a; }
    }
    out.active = true;
    if (best === null) {
      out.vel = [0, 0]; out.vz = 1.5; out.reason = 'boxed in - climbing';
    } else {
      const v = Math.max(1.5, speed * 0.6);
      out.vel = [Math.cos(best) * v, Math.sin(best) * v];
      out.reason = `detour ${Math.round(((wrap(best - ga)) * 180) / Math.PI)}° off track`;
      out.chosen_angle = best;
    }
    // close-range repulsion
    repel(out.vel);
    if (!st.active) { st.since = t; node.log('WARN', `Obstacle within ${out.min_range.toFixed(1)} m on path - avoiding (${out.reason})`); }
    st.active = true; st.prevAng = best;
    out.active_time = t - st.since;
    pub.publish(out);
  });

  return { node, reset };
}
