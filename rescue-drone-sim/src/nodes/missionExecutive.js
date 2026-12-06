// mission_executive: the decision-making brain. A state machine for the SAR mission
// (preflight -> takeoff -> search -> investigate -> RTL -> land) with failsafe arbitration.
// Every problem it detects is logged as PROBLEM -> DECISION on /mission/events.
//
// It only uses ROS topics plus the *prior* map (dry landing sites, mapped buildings) -
// never the simulator's hidden fault state.

import { HOME, WATER_LEVEL } from '../sim/world.js';
import { lawnmower, laneSpacing, hoverPower, AREA_CENTER } from './support.js';
import { detectionModel } from './perception.js';

const G = 9.81;
const AIRBORNE = new Set(['TAKEOFF', 'SEARCH', 'INVESTIGATE', 'HOLD', 'RTL', 'LAND', 'EMERGENCY_LAND']);

export function createMissionExecutive(core, map) {
  const node = core.createNode('mission_executive');
  const pubSp = node.createPublisher('/fc/setpoint', 'sim_msgs/msg/Setpoint');
  const pubState = node.createPublisher('/mission/state', 'sim_msgs/msg/MissionState');
  const pubEvt = node.createPublisher('/mission/events', 'sim_msgs/msg/MissionEvent');
  const pubTag = node.createPublisher('/rescue/survivors', 'sim_msgs/msg/GeoTag');
  const pubRelease = node.createPublisher('/payload/release', 'std_msgs/msg/Empty');
  const pubHeater = node.createPublisher('/camera/lens_heater', 'std_msgs/msg/Bool');
  const pubPlanReq = node.createPublisher('/mission/plan_request', 'sim_msgs/msg/PlanRequest');
  const pubPreflight = node.createPublisher('/mission/preflight', 'sim_msgs/msg/PreflightReport');
  const pubTrackStatus = node.createPublisher('/rescue/track_status', 'sim_msgs/msg/TrackStatus');

  let st;
  const sub = {};
  function reset() {
    st = {
      state: 'IDLE', reason: 'Waiting for start', resume: null, wps: [], wpIdx: 0, deferred: [], plan: null,
      holdPos: null, holdWhy: null, target: null, landSite: null, inv: null, tags: [], rejected: [],
      speed: null, searchAlt: null, baseAlt: null, kits: 0, fs: {}, progress: { best: Infinity, t: 0 },
      windHigh: null, stuckWind: null, windDescents: 0, lastAdapt: 0, impactT: -99, avoidLogged: false,
      glitchUntil: 0, events: [], handled: new Set(), completed: false, startT: null, coveredLen: 0, recentDet: [], landReason: '',
    };
    for (const k of Object.keys(sub)) sub[k] = null;
  }
  reset();

  // ---------------------------------------------------------------- subscriptions
  const S = (topic, type, key) => node.createSubscription(topic, type, (m) => { sub[key] = m; });
  S('/drone/odom_est', 'nav_msgs/msg/Odometry', 'est');
  S('/drone/battery', 'sensor_msgs/msg/BatteryState', 'bat');
  S('/battery/estimate', 'sim_msgs/msg/EnergyEstimate', 'energy');
  S('/diagnostics', 'diagnostic_msgs/msg/DiagnosticArray', 'diag');
  S('/telemetry/link_status', 'sim_msgs/msg/LinkStatus', 'link');
  S('/fc/status', 'sim_msgs/msg/FcStatus', 'fc');
  S('/avoid/cmd', 'sim_msgs/msg/AvoidCmd', 'avoid');
  S('/perception/status', 'sim_msgs/msg/PerceptionStatus', 'pq');
  S('/rescue/candidates', 'sim_msgs/msg/TrackArray', 'tracks');
  S('/sim/ground_truth', 'nav_msgs/msg/Odometry', 'truth'); // only used for the "vehicle lost" signal
  node.createSubscription('/gcs/geofence_update', 'sim_msgs/msg/Geofence', (m) => {
    const prev = sub.zones || [];
    sub.zones = m.zones;
    if (m.zones.length > prev.length && AIRBORNE.has(st.state)) {
      const z = m.zones[m.zones.length - 1];
      const inside = sub.est && Math.hypot(sub.est.position[0] - z.x, sub.est.position[1] - z.y) < z.r;
      event('warn', `Temporary no-fly zone announced (${z.label}, r=${z.r} m)`,
        inside ? 'Inside the zone: exiting by the shortest route; waypoints inside are deferred until it expires'
          : 'Geofence updated: local planner treats it as an obstacle; waypoints inside are deferred until it expires');
    } else if (m.zones.length < prev.length && AIRBORNE.has(st.state)) {
      event('info', 'No-fly zone expired', st.deferred.length ? `Re-inserting ${st.deferred.length} deferred waypoint(s)` : 'Normal routing restored');
    }
  });
  node.createSubscription('/mission/waypoints', 'nav_msgs/msg/Path', (m) => {
    st.plan = m;
    st.wps = m.waypoints.map((w) => ({ ...w }));
    st.wpIdx = 0; st.segFor = -1;
    st.progress = { best: Infinity, t: node.now() };
  });
  node.createSubscription('/perception/detections', 'vision_msgs/msg/Detection2DArray', (m) => {
    const t = node.now();
    for (const d of m.detections) if (d.world) st.recentDet.push({ t, p: d.world, s: d.score });
    st.recentDet = st.recentDet.filter((r) => t - r.t < 40);
  });
  node.createSubscription('/drone/imu', 'sensor_msgs/msg/Imu', (m) => {
    const a = m.linear_acceleration;
    const agl = sub.est ? sub.est.position[2] - groundAt(sub.est.position[0], sub.est.position[1]) : 0;
    if (['SEARCH', 'INVESTIGATE', 'RTL', 'HOLD'].includes(st.state) && agl > 3 && Math.hypot(a[0], a[1], a[2]) > 12 && node.now() - st.impactT > 5) {
      st.impactT = node.now();
      event('warn', `Sudden impact detected (IMU spike ${Math.hypot(...a).toFixed(0)} m/s²) - possible bird strike or debris`, 'Stabilising attitude; checking ESC telemetry for motor/prop damage');
    }
  });
  node.createSubscription('/rescue/cmd', 'std_msgs/msg/String', (m) => command(String(m.data).trim().toLowerCase()));

  // ---------------------------------------------------------------- helpers
  function event(severity, problem, action) {
    const e = { header: core.header(), t: node.now(), severity, problem, action, state: st.state };
    st.events.push(e);
    pubEvt.publish(e);
    node.log(severity === 'critical' ? 'ERROR' : severity === 'warn' ? 'WARN' : 'INFO', `${problem} -> ${action}`);
  }
  function setState(s, reason) {
    if (st.state !== s) node.log('INFO', `State ${st.state} -> ${s}: ${reason}`);
    st.state = s; st.reason = reason;
  }
  const pos = () => sub.est.position;
  const d2 = (a, b) => Math.hypot(a[0] - b[0], a[1] - b[1]);
  const groundAt = (x, y) => Math.max(map.surfaceHeight(x, y), WATER_LEVEL);

  function nearestDry(maxDist, allowRoof = true) {
    let best = null, bd = Infinity;
    for (const s of map.dry) {
      const dd = Math.max(0, d2(pos(), [s.x, s.y]) - s.r * 0.6);
      if (dd < bd) { bd = dd; best = s; }
    }
    // a flat roof also works in an emergency
    for (const b of map.boxes) {
      if (b.kind !== 'house' || !allowRoof) continue;
      const dd = d2(pos(), [b.x, b.y]);
      if (dd < bd * 0.8 && dd < 40) { bd = dd; best = { x: b.x, y: b.y, r: Math.min(b.w, b.d) / 2, name: 'flat roof', roof: true }; }
    }
    if (!best || bd > maxDist) return null;
    // aim at a point inside the site, on the near side
    const p = pos();
    const dx = p[0] - best.x, dy = p[1] - best.y, m = Math.hypot(dx, dy) || 1;
    const inset = Math.min(m, best.r * 0.4);
    return { ...best, tx: best.x + (dx / m) * inset, ty: best.y + (dy / m) * inset, dist: bd };
  }

  function startLand(reason, site = null, emergency = false) {
    const p = pos();
    const tx = site ? site.tx ?? site.x : p[0], ty = site ? site.ty ?? site.y : p[1];
    st.landSite = { x: tx, y: ty, ground: groundAt(tx, ty), name: site?.name || (map.isWater(tx, ty) ? 'flood water (ditching)' : 'current position') };
    st.landReason = reason;
    setState(emergency ? 'EMERGENCY_LAND' : 'LAND', reason);
  }

  function startRtl(reason, speed = null) {
    if (['RTL', 'LAND', 'EMERGENCY_LAND'].includes(st.state)) return;
    st.rtlSpeed = speed;
    st.rtlAlt = Math.max(Math.min(st.searchAlt ?? 25, 40), 20);
    setState('RTL', reason);
  }

  function enterHold(why, reason) {
    if (st.state === 'HOLD' && st.holdWhy === why) return;
    if (!['HOLD', 'LAND', 'EMERGENCY_LAND', 'RTL'].includes(st.state)) st.resume = st.state;
    else if (st.state === 'RTL') st.resume = 'RTL';
    st.holdWhy = why;
    st.holdPos = pos().slice();
    setState('HOLD', reason);
  }

  function resumeFromHold(msg) {
    const r = st.resume || 'SEARCH';
    st.holdWhy = null;
    setState(r, msg);
  }

  // Canopy/elevation-model clearance along a segment (trees, houses, buildings from the prior map).
  // Tall point structures (towers, tanks, unmapped cranes) are not in the model: LiDAR must handle them.
  function segClearance(a, b, buffer = 8) {
    const dx = b[0] - a[0], dy = b[1] - a[1], L2 = dx * dx + dy * dy || 1;
    const distTo = (x, y) => {
      const u = Math.max(0, Math.min(1, ((x - a[0]) * dx + (y - a[1]) * dy) / L2));
      return Math.hypot(x - (a[0] + u * dx), y - (a[1] + u * dy));
    };
    let h = 0;
    for (const c of map.cyls) if (c.kind === 'tree' && distTo(c.x, c.y) < c.r + buffer) h = Math.max(h, c.h);
    for (const bx of map.boxes) if ((bx.kind === 'house' || bx.kind === 'building') && distTo(bx.x, bx.y) < Math.hypot(bx.w, bx.d) / 2 + buffer) h = Math.max(h, bx.h);
    return h + 3;
  }

  function inZone(x, y, margin = 6) {
    const t = node.now();
    return (sub.zones || []).find((z) => z.until > t && Math.hypot(x - z.x, y - z.y) < z.r + margin);
  }

  // --------------------------------------------------------- pre-flight checks
  function preflight() {
    const P = core.params, checks = [];
    const mass = P['airframe.mass'];
    const ratio = (mass * G) / (4 * P['airframe.motor_max_thrust']);
    checks.push({ name: 'Thrust-to-weight', status: ratio > 0.75 ? 'fail' : ratio > 0.6 ? 'warn' : 'ok', detail: `hover throttle ≈ ${(ratio * 100).toFixed(0)}% (T/W ${(1 / ratio).toFixed(2)})` });
    const gpsOk = sub.est && sub.est.gps_ok;
    checks.push({ name: 'GNSS fix', status: gpsOk ? 'ok' : 'fail', detail: gpsOk ? `σ ≈ ${sub.est.pos_std.toFixed(1)} m` : 'no 3D fix' });
    const cellV = sub.bat ? sub.bat.cell_voltage : 0;
    checks.push({ name: 'Battery voltage', status: cellV < 3.6 ? 'fail' : cellV < 3.75 ? 'warn' : 'ok', detail: `${cellV.toFixed(2)} V/cell, ${((sub.bat?.percentage ?? 0) * 100).toFixed(0)}%` });
    // predicted sag at hover from the configured pack resistance (IR-meter check)
    {
      const cells = P['battery.cells'], temp = P['env.temperature'];
      const R = (P['battery.internal_resistance'] / 1000) * (temp < 20 ? 1 + 0.03 * (20 - temp) : 1);
      const Voc = (sub.bat?.voltage ?? cells * 4.2);
      const Phov = hoverPower(P, mass) * 1.15;
      const disc = Voc * Voc - 4 * R * Phov;
      const Vl = disc > 0 ? (Voc + Math.sqrt(disc)) / 2 : 0;
      const cl = Vl / cells, crit = P['failsafe.critical_voltage'];
      checks.push({ name: 'Voltage under load', status: cl < crit + 0.05 ? 'fail' : cl < crit + 0.2 ? 'warn' : 'ok', detail: `≈ ${cl.toFixed(2)} V/cell at ${Phov.toFixed(0)} W (R ${(R * 1000).toFixed(0)} mΩ @ ${temp}°C, critical ${crit} V)` });
    }
    // energy for the whole mission
    const plan = lawnmower(P, P['mission.altitude']);
    let len = 0;
    for (let i = 1; i < plan.waypoints.length; i++) len += d2([plan.waypoints[i].x, plan.waypoints[i].y], [plan.waypoints[i - 1].x, plan.waypoints[i - 1].y]);
    const first = plan.waypoints[0], last = plan.waypoints[plan.waypoints.length - 1];
    len += d2(HOME, [first.x, first.y]) + d2(HOME, [last.x, last.y]);
    const tMission = len / Math.min(P['control.max_speed'], 8) + (2 * P['mission.altitude']) / 1.5 + 90;
    const pw = hoverPower(P, mass) * 1.12;
    const needWh = (pw * tMission) / 3600;
    const availWh = (sub.bat?.remaining_wh ?? 0) * (1 - P['failsafe.rtl_reserve'] / 100);
    checks.push({ name: 'Mission energy', status: needWh > availWh ? 'warn' : 'ok', detail: `needs ≈ ${needWh.toFixed(0)} Wh (${(tMission / 60).toFixed(1)} min @ ${pw.toFixed(0)} W), usable ${availWh.toFixed(0)} Wh` + (needWh > availWh ? ' - partial coverage, auto-RTL will trigger' : '') });
    const ws = P['env.wind_speed'];
    checks.push({ name: 'Forecast wind', status: ws > P['failsafe.max_wind'] ? 'fail' : ws > 0.7 * P['failsafe.max_wind'] ? 'warn' : 'ok', detail: `${ws.toFixed(1)} m/s (limit ${P['failsafe.max_wind']} m/s)` });
    checks.push({ name: 'Obstacle sensing', status: P['sensors.lidar'] ? 'ok' : 'warn', detail: P['sensors.lidar'] ? `LiDAR ${P['sensors.lidar_range']} m` : 'none - relies on the prior map only' });
    const pr = passRecall(P['mission.altitude']);
    checks.push({ name: 'Detection quality', status: pr < 0.5 ? 'warn' : 'ok', detail: `predicted per-pass recall ${(pr * 100).toFixed(0)}% at ${P['mission.altitude']} m` });
    const ok = !checks.some((c) => c.status === 'fail');
    pubPreflight.publish({ header: core.header(), ok, checks });
    return { ok, checks };
  }

  // per-pass probability of confirming a person at altitude h with current conditions
  function passRecall(h, speed = null) {
    const P = core.params;
    const pq = sub.pq || { light: P['env.daylight'], rain: P['env.rain'], lens_fog: 0, blur_px: 0 };
    const v = speed ?? Math.min(P['control.max_speed'], st.speed ?? 99);
    const hfov = (P['perception.hfov'] * Math.PI) / 180, W = P['perception.image_width'];
    const agl = Math.max(1, h - WATER_LEVEL);
    const gsd = (2 * agl * Math.tan(hfov / 2)) / W;
    const exposure = 0.004 / Math.max(0.08, pq.light * (1 - 0.4 * pq.rain));
    const img = { light: pq.light, rain: pq.rain, lens_fog: pq.lens_fog, blur_px: (v * exposure) / gsd };
    const mean = detectionModel({ size_px: 0.6 / gsd, occlusion: 0.15, kind: 'person', likeness: 1 }, img, P);
    const thr = P['perception.conf_threshold'];
    const p = 1 - normCdf((thr - mean) / 0.12);
    const frames = Math.max(1, Math.floor(((2 * agl * Math.tan(hfov / 2)) / Math.max(v, 0.5)) * P['perception.fps'] * 0.8));
    const k = P['perception.confirm_hits'];
    // P(at least k successes in n frames) - binomial tail
    let tail = 0;
    for (let i = k; i <= frames; i++) tail += binom(frames, i) * p ** i * (1 - p) ** (frames - i);
    return Math.min(1, tail);
  }

  // ---------------------------------------------------------------- commands
  function command(c) {
    if (c === 'start') {
      if (!['IDLE', 'LANDED', 'COMPLETE'].includes(st.state)) return;
      const pf = preflight();
      if (!pf.ok) {
        const bad = pf.checks.filter((x) => x.status === 'fail').map((x) => `${x.name}: ${x.detail}`).join('; ');
        event('critical', `Pre-flight check failed (${bad})`, 'Take-off refused - fix the parameters and try again');
        return;
      }
      for (const w of pf.checks.filter((x) => x.status === 'warn')) event('warn', `Pre-flight: ${w.name} - ${w.detail}`, 'Proceeding with caution');
      const P = core.params;
      st.baseAlt = st.searchAlt = P['mission.altitude'];
      st.speed = P['control.max_speed'];
      st.kits = 0; st.completed = false; st.startT = node.now();
      pubPlanReq.publish({ altitude: st.searchAlt });
      st.target = [HOME[0], HOME[1], HOME[2] + st.searchAlt];
      setState('TAKEOFF', 'Pre-flight checks passed');
      event('info', 'Mission started', `Taking off to ${st.searchAlt} m, lawnmower search of ${P['mission.area_width']}×${P['mission.area_height']} m`);
    } else if (c === 'pause' || c === 'hold') {
      if (AIRBORNE.has(st.state)) enterHold('user', 'Operator hold');
    } else if (c === 'resume') {
      if (st.state === 'HOLD') resumeFromHold('Operator resume');
    } else if (c === 'rtl') {
      if (AIRBORNE.has(st.state)) startRtl('Operator RTL');
    } else if (c === 'land') {
      if (AIRBORNE.has(st.state)) startLand('Operator land');
    }
  }

  // ---------------------------------------------------------------- failsafes
  function failsafes() {
    const P = core.params, t = node.now(), fs = st.fs, e = sub.est;
    const p = pos();
    const landing = st.state === 'LAND' || st.state === 'EMERGENCY_LAND';

    // 1) Motors (ESC telemetry)
    const dg = sub.diag;
    if (dg && dg.motor_fault === 'failed' && !fs.motorFail) {
      fs.motorFail = true;
      const site = nearestDry(25);
      event('critical', `Motor ${dg.worst_index + 1} failure (ESC reports ${(dg.worst_health * 100).toFixed(0)}% thrust)`,
        site ? `Yaw control lost - spinning controlled descent onto ${site.name} ${site.dist.toFixed(0)} m away` : 'Yaw control lost - no dry ground within reach, controlled descent here (ditching risk). Last position sent to GCS');
      startLand('Motor failure', site, true);
      return;
    }
    if (dg && dg.motor_fault === 'degraded' && !fs.motorDeg && !fs.motorFail) {
      fs.motorDeg = true;
      const healthy = dg.motors.reduce((a, m) => a + m.health, 0);
      const mass = P['airframe.mass'] - st.kits * P['mission.kit_mass'];
      const ratio = (mass * G) / (healthy * P['airframe.motor_max_thrust']);
      if (ratio > 0.8) {
        const site = nearestDry(80);
        event('critical', `Motor ${dg.worst_index + 1} degraded to ${(dg.worst_health * 100).toFixed(0)}% - hover needs ${(ratio * 100).toFixed(0)}% of remaining thrust`, `Not enough control margin to fly home - landing at ${site ? site.name : 'current position'}`);
        startLand('Motor degraded', site, true);
      } else {
        event('warn', `Motor ${dg.worst_index + 1} degraded to ${(dg.worst_health * 100).toFixed(0)}% (vibration ↑, ESC temp ↑)`, `Abort search; RTL at reduced speed 3 m/s (hover margin ${(100 - ratio * 100).toFixed(0)}%)`);
        startRtl('Motor degraded', 3);
      }
      return;
    }

    // 2) Battery
    const en = sub.energy;
    if (en && en.status === 'critical' && !fs.batCrit) {
      fs.batCrit = true;
      const site = nearestDry(30);
      event('critical', `Battery critical (${en.cell_voltage.toFixed(2)} V/cell under load)`, `Immediate landing ${site ? 'on ' + site.name : 'at current position'} to avoid brown-out`);
      startLand('Battery critical', site, true);
      return;
    }
    if (en && en.status === 'rtl' && !fs.batRtl && !landing && st.state !== 'RTL') {
      fs.batRtl = true;
      event('warn', `Battery: ${en.avail_wh.toFixed(1)} Wh usable vs ${en.need_wh.toFixed(1)} Wh needed to fly ${d2(p, HOME).toFixed(0)} m home (ground speed ${en.ground_speed_home.toFixed(1)} m/s)`, 'Smart RTL: abandoning the rest of the search, queued geo-tags kept');
      startRtl('Low battery (energy-to-home)');
      return;
    }

    // 3) GNSS loss / glitch
    if (!e.gps_ok) {
      if (fs.gpsLost == null) {
        fs.gpsLost = t;
        if (e.flow_ok) {
          event('warn', 'GPS fix lost (no satellites)', `Optical flow is healthy - navigating on flow + IMU, RTL (position σ ${e.pos_std.toFixed(1)} m)`);
          startRtl('GPS lost - flow navigation');
        } else if (!landing) {
          event('warn', 'GPS fix lost (no satellites)', `Holding on IMU dead-reckoning for up to ${P['failsafe.gps_timeout']} s waiting for the fix to return`);
          enterHold('gps', 'GPS lost - dead reckoning');
        }
      } else if (t - fs.gpsLost > P['failsafe.gps_timeout'] * (fs.gpsClimb ? 3 : 1) && !fs.gpsLand && !e.flow_ok) {
        const site = nearestDry(35, false); // no roof landings on dead-reckoning
        const water = map.isWater(p[0], p[1]);
        if (!site && water && !fs.gpsClimb && en && en.status === 'ok') {
          fs.gpsClimb = true;
          st.holdPos = [st.holdPos[0], st.holdPos[1], Math.min(p[2] + 10, P['failsafe.geofence_alt'] - 5)];
          event('warn', `GPS still lost after ${P['failsafe.gps_timeout']} s over flood water, no dry ground within dead-reckoning range`,
            'Ditching would lose the drone: climbing 10 m for a clearer sky view and holding while battery and dead-reckoning uncertainty allow');
          return;
        }
        if (fs.gpsClimb && en && en.status === 'ok' && e.pos_std < 12) return; // keep waiting
        fs.gpsLand = true;
        if (!site && water) {
          const far = nearestDry(150, false);
          if (far) {
            event('critical', `GPS outage persists (σ ${e.pos_std.toFixed(1)} m${en && en.status !== 'ok' ? ', battery reserve reached' : ''})`, `Best-effort dead-reckoning flight to ${far.name} (${far.dist.toFixed(0)} m) at low speed rather than ditching`);
            startLand('GPS lost (DR to dry ground)', far, true);
            return;
          }
        }
        event('critical', `GPS still lost after ${P['failsafe.gps_timeout']} s - position uncertainty ${e.pos_std.toFixed(1)} m and growing`,
          site ? `EKF failsafe: short dead-reckoning hop to ${site.name} (${site.dist.toFixed(0)} m) and land` : 'EKF failsafe: land in place (no dry ground within dead-reckoning range)');
        startLand('GPS lost (EKF failsafe)', site, true);
      }
    } else if (fs.gpsLost != null) {
      const out = t - fs.gpsLost;
      fs.gpsLost = null; fs.gpsClimb = false;
      if (st.state === 'HOLD' && st.holdWhy === 'gps') {
        event('info', `GPS fix restored after ${out.toFixed(0)} s`, 'EKF position reset; resuming mission');
        resumeFromHold('GPS restored');
      } else if (fs.gpsLand && landing && st.landReason.startsWith('GPS') && p[2] - st.landSite.ground > 5) {
        fs.gpsLand = false;
        event('info', `GPS fix restored during failsafe landing (${(p[2] - st.landSite.ground).toFixed(0)} m AGL)`, 'Aborting landing; resuming the mission');
        st.target = null;
        setState('SEARCH', 'GPS restored');
      } else event('info', `GPS fix restored after ${out.toFixed(0)} s`, 'Back to GNSS-aided navigation');
    }
    if (e.gps_glitch && t > st.glitchUntil) {
      st.glitchUntil = t + 8;
      event('warn', 'GPS glitch: position jump rejected by the EKF innovation gate (multipath off water/roofs)', 'Speed limited to 2 m/s while the estimator re-converges');
    }

    // 4) Heading (compass)
    if (e.heading_source === 'gsf' && !fs.gsf) {
      fs.gsf = true;
      event('warn', `Compass disagrees with GPS motion by ${Math.abs(e.heading_innov_deg).toFixed(0)}° (toilet-bowling)`, 'EKF switched yaw source to GSF (GPS-velocity) estimator; magnetometer ignored');
    } else if (e.heading_source === 'compass' && fs.gsf) { fs.gsf = false; event('info', 'Magnetometer consistent again', 'Yaw source back to compass'); }

    // 5) Wind
    const fc = sub.fc;
    if (fc && !landing) {
      if (fc.wind_speed > P['failsafe.max_wind']) {
        if (st.windHigh == null) st.windHigh = t;
        if (t - st.windHigh > 5 && !fs.wind) {
          fs.wind = true;
          event('warn', `Estimated wind ${fc.wind_speed.toFixed(1)} m/s exceeds limit ${P['failsafe.max_wind']} m/s`, 'Abort search, RTL while there is still control authority');
          startRtl('Wind above limit');
        }
      } else st.windHigh = null;
      // can't make headway (tilt-saturated and not closing on the target)
      const vgs = Math.hypot(e.velocity[0], e.velocity[1]);
      if (fc.tilt_saturated && vgs < 1.0 && ['SEARCH', 'RTL', 'INVESTIGATE'].includes(st.state)) {
        if (st.stuckWind == null) st.stuckWind = t;
        if (t - st.stuckWind > 6) {
          st.stuckWind = null;
          if (st.windDescents < 2) {
            st.windDescents++;
            st.searchAlt = Math.max(12, (st.searchAlt ?? 25) - 8);
            st.windCeil = st.searchAlt;
            if (st.rtlAlt) st.rtlAlt = Math.max(12, st.rtlAlt - 8);
            event('warn', `Cannot make headway: tilt saturated at ${P['airframe.max_tilt']}°, ground speed ${vgs.toFixed(1)} m/s`, `Descending 8 m to ${st.searchAlt} m where wind is weaker (boundary-layer shear)`);
          } else if (!fs.windLand) {
            fs.windLand = true;
            const site = nearestDry(150);
            event('critical', 'Still unable to penetrate the wind after descending', site ? `Diverting downwind/nearby to ${site.name} to land and wait it out` : 'Landing at the current position');
            startLand('Wind - cannot make headway', site, true);
          }
        }
      } else st.stuckWind = null;
    }

    // 6) Telemetry link
    const ln = sub.link;
    if (ln) {
      if (!ln.connected && ln.lost_for > P['failsafe.gcs_timeout'] && !fs.gcs) {
        fs.gcs = true;
        const act = P['failsafe.gcs_action'];
        event('warn', `No telemetry to the ground station for ${ln.lost_for.toFixed(0)} s (${ln.queued} message(s) queued)`,
          act === 'continue' ? 'GCS failsafe = continue: searching autonomously, geo-tags are buffered and resent when the link returns' : act === 'rtl' ? 'GCS failsafe: RTL to regain the link' : 'GCS failsafe: landing');
        if (act === 'rtl') startRtl('Telemetry lost');
        if (act === 'land') startLand('Telemetry lost', nearestDry(40));
      }
      if (ln.connected && fs.gcs) { fs.gcs = false; event('info', 'Telemetry link restored', `Buffered geo-tags delivered (${ln.delivered} total)`); }
    }

    // 7) Altitude geofence
    if (p[2] > P['failsafe.geofence_alt'] && !fs.fenceAlt) {
      fs.fenceAlt = true;
      event('warn', `Altitude geofence breached (${p[2].toFixed(0)} m > ${P['failsafe.geofence_alt']} m)`, 'Descending back inside the fence');
    } else if (p[2] < P['failsafe.geofence_alt'] - 5) fs.fenceAlt = false;

    // 8) Camera quality: lens fog
    const pq = sub.pq;
    if (pq && pq.lens_fog > 0.3 && !fs.fog && ['SEARCH', 'INVESTIGATE'].includes(st.state)) {
      fs.fog = true;
      pubHeater.publish({ data: true });
      event('warn', `Camera image quality dropped (lens fog ${(pq.lens_fog * 100).toFixed(0)}%, expected recall ${(pq.expected_recall * 100).toFixed(0)}%)`, 'Lens heater ON; holding position so this strip is not searched blind');
      enterHold('fog', 'Clearing lens');
    }
    if (pq && fs.fog && pq.lens_fog < 0.05) {
      fs.fog = false;
      pubHeater.publish({ data: false });
      event('info', 'Lens clear', 'Heater OFF, resuming search');
      if (st.state === 'HOLD' && st.holdWhy === 'fog') resumeFromHold('Lens clear');
    }

    // 9) Obstacles (log episodes)
    const av = sub.avoid;
    if (av && av.active && !st.avoidLogged) {
      st.avoidLogged = true;
      event('warn', `Obstacle on the flight path (LiDAR ${isFinite(av.min_range) ? av.min_range.toFixed(1) + ' m' : 'virtual fence'})`, `Local planner: ${av.reason}`);
    } else if (av && !av.active) st.avoidLogged = false;

    // 10) Adaptive search (rain, darkness, blur)
    if (P['mission.adaptive'] && st.state === 'SEARCH' && t - st.lastAdapt > 5 && st.baseAlt) {
      st.lastAdapt = t;
      // search over (altitude, speed): keep predicted recall >= 80% while maximising coverage rate
      const vmax = P['control.max_speed'];
      const speeds = [vmax, 5, 4, 3, 2].filter((v, i, a) => v <= vmax && a.indexOf(v) === i);
      let best = null, bestRate = -1, fallback = null, fbRecall = -1;
      for (let h = Math.min(st.baseAlt, st.windCeil ?? Infinity); h >= 12; h -= 1) {
        for (const v of speeds) {
          const r = passRecall(h, v);
          const rate = laneSpacing(P, h) * v;
          if (r >= 0.8 && rate > bestRate) { best = { h, v }; bestRate = rate; }
          if (r > fbRecall) { fbRecall = r; fallback = { h, v }; }
        }
      }
      const pick = best ?? fallback;
      if (Math.abs(pick.h - st.searchAlt) >= 3 || Math.abs(pick.v - (st.speed ?? vmax)) >= 1) {
        const old = st.searchAlt, oldV = st.speed ?? vmax;
        const before = passRecall(old, oldV);
        st.searchAlt = pick.h; st.speed = pick.v;
        const pr = passRecall(pick.h, pick.v);
        if (Math.abs(pick.h - old) >= 3) pubPlanReq.publish({ altitude: pick.h, from_y: p[1], start_x: p[0], replan: true });
        if (pr > before + 0.02 || pick.h < old || pick.v < oldV) {
          event('warn', `Detection quality low at ${old} m / ${oldV} m/s (predicted recall ${(before * 100).toFixed(0)}%: light ${(pq?.light ?? 1).toFixed(2)}, rain ${(pq?.rain ?? 0).toFixed(2)}, blur ${(pq?.blur_px ?? 0).toFixed(1)} px)`,
            `Adaptive search: ${pick.h} m at ${pick.v} m/s (less motion blur, more pixels; canopy-following keeps clearance) with ${laneSpacing(P, pick.h).toFixed(0)} m lanes → recall ${(pr * 100).toFixed(0)}%` + (best === null ? ' - still poor; a thermal camera is recommended' : ''));
        } else {
          event('info', `Conditions improved (recall at ${pick.h} m / ${pick.v} m/s: ${(pr * 100).toFixed(0)}%)`, `Climbing/speeding up to ${pick.h} m at ${pick.v} m/s to cover the area faster`);
        }
      }
    }
  }

  // ---------------------------------------------------------------- state machine
  function step() {
    const P = core.params, t = node.now(), e = sub.est;
    if (!e) return;
    if (sub.truth && sub.truth.crashed && st.state !== 'CRASHED') {
      setState('CRASHED', sub.truth.crash_reason);
      event('critical', `Vehicle lost: ${sub.truth.crash_reason}`, 'Mission terminated. Last known position and all geo-tags already sent are kept by the GCS');
    }
    if (st.state === 'CRASHED') { pubSp.publish({ mode: 'idle' }); return; }

    if (AIRBORNE.has(st.state) && st.state !== 'TAKEOFF') failsafes();

    const p = pos();
    let speed = Math.min(st.speed ?? P['control.max_speed'], P['control.max_speed']);
    if (t < st.glitchUntil) speed = Math.min(speed, 2);
    const fenceAlt = P['failsafe.geofence_alt'];
    const capZ = (z) => Math.min(z, fenceAlt - 2);

    switch (st.state) {
      case 'IDLE': case 'LANDED': case 'COMPLETE':
        pubSp.publish({ mode: 'idle' });
        break;

      case 'TAKEOFF': {
        pubSp.publish({ mode: 'takeoff', pos: st.target, speed: 1 });
        if (p[2] > st.target[2] - 1.5) setState('SEARCH', 'Reached search altitude');
        break;
      }

      case 'SEARCH': {
        // survivors to investigate?
        const cand = (sub.tracks?.tracks || []).find((tr) => tr.confirmed && tr.status === 'candidate' && !st.handled.has(tr.id)
          && !st.tags.some((g) => d2(g.position, tr.pos) < 8) && !st.rejected.some((r) => d2(r, tr.pos) < 6));
        if (cand && (!sub.energy || sub.energy.status === 'ok')) {
          st.inv = { id: cand.id, pos: cand.pos.slice(), start: t, hoverStart: null, conf: cand.maxScore };
          st.handled.add(cand.id);
          pubTrackStatus.publish({ id: cand.id, status: 'investigating' });
          setState('INVESTIGATE', `Candidate #${cand.id} (conf ${cand.maxScore.toFixed(2)})`);
          event('info', `Possible survivor: track #${cand.id}, ${cand.recent} hits, max confidence ${cand.maxScore.toFixed(2)}`, `Pausing lawnmower; descending to ${P['mission.investigate_alt']} m AGL to verify`);
          break;
        }
        if (!st.wps.length) { pubSp.publish({ mode: 'pos', pos: [p[0], p[1], st.searchAlt], speed }); break; }
        if (st.wpIdx >= st.wps.length) {
          const ready = st.deferred.filter((w) => !inZone(w.x, w.y));
          if (ready.length) {
            st.deferred = st.deferred.filter((w) => inZone(w.x, w.y));
            st.wps.push(...ready);
            break;
          }
          st.completed = true;
          event('info', `Search pattern complete (${st.tags.length} survivor(s) geo-tagged${st.deferred.length ? `, ${st.deferred.length} waypoint(s) skipped in no-fly zone` : ''})`, 'Returning to launch');
          startRtl('Search complete');
          break;
        }
        const w = st.wps[st.wpIdx];
        if (inZone(w.x, w.y, 2)) {
          st.deferred.push(w); st.wpIdx++;
          st.progress = { best: Infinity, t };
          break;
        }
        if (st.segFor !== st.wpIdx) {
          const prev = st.wpIdx > 0 ? st.wps[st.wpIdx - 1] : { x: p[0], y: p[1] };
          st.segFor = st.wpIdx;
          st.segClear = segClearance([prev.x, prev.y], [w.x, w.y]);
        }
        let tz = capZ(Math.max(st.searchAlt, groundAt(w.x, w.y) + 6, st.segClear));
        if (sub.avoid?.active) tz = capZ(Math.max(tz, segClearance(p, p, 18))); // detours leave the lane: clear local canopy
        pubSp.publish({ mode: 'pos', pos: [w.x, w.y, tz], speed });
        const dist = d2(p, [w.x, w.y]);
        if (dist < 3) { st.wpIdx++; st.progress = { best: Infinity, t }; }
        else if (dist < st.progress.best - 1) st.progress = { best: dist, t };
        else if (t - st.progress.t > 25) {
          event('warn', `No progress toward waypoint ${st.wpIdx + 1} for 25 s (blocked or boxed in)`, 'Skipping it and continuing with the next lane');
          st.wpIdx++; st.progress = { best: Infinity, t };
        }
        break;
      }

      case 'INVESTIGATE': {
        const inv = st.inv;
        // visual servoing: re-centre on fresh detections of this target
        const fresh = st.recentDet.filter((r) => t - r.t < 1 && d2(r.p, inv.pos) < 8 && r.s >= 0.5);
        if (fresh.length) {
          const mx = fresh.reduce((a, r) => a + r.p[0], 0) / fresh.length, my = fresh.reduce((a, r) => a + r.p[1], 0) / fresh.length;
          inv.pos[0] += (mx - inv.pos[0]) * 0.05; inv.pos[1] += (my - inv.pos[1]) * 0.05;
        }
        const gz = groundAt(inv.pos[0], inv.pos[1]);
        // stay above mapped canopy/roofs within 6 m of the hover point
        let clear = 0;
        for (const c of map.cyls) if (c.kind !== 'crane' && Math.hypot(c.x - inv.pos[0], c.y - inv.pos[1]) < c.r + 6) clear = Math.max(clear, c.h + 2.5);
        for (const b of map.boxes) if (Math.abs(b.x - inv.pos[0]) < b.w / 2 + 6 && Math.abs(b.y - inv.pos[1]) < b.d / 2 + 6) clear = Math.max(clear, b.h + 2.5);
        const tz = Math.max(gz + P['mission.investigate_alt'], clear);
        pubSp.publish({ mode: 'pos', pos: [inv.pos[0], inv.pos[1], tz], speed: Math.min(speed, 4) });
        const close = d2(p, inv.pos) < 4 && Math.abs(p[2] - tz) < 1.5;
        if (close && inv.hoverStart === null) inv.hoverStart = t;
        if (!close && inv.hoverStart === null && t - inv.start > 60) {
          event('warn', `Could not reach candidate #${inv.id} in 60 s`, 'Abandoning verification, resuming search');
          st.rejected.push(inv.pos.slice());
          pubTrackStatus.publish({ id: inv.id, status: 'rejected' });
          setState('SEARCH', 'Investigation timeout');
          break;
        }
        if (inv.hoverStart !== null && t - inv.hoverStart >= P['mission.hover_time']) {
          const hits = st.recentDet.filter((r) => r.t >= inv.hoverStart && d2(r.p, inv.pos) < 6 && r.s >= 0.55);
          const frames = Math.max(1, (t - inv.hoverStart) * P['perception.fps']);
          const meanS = hits.length ? hits.reduce((a, h) => a + h.s, 0) / hits.length : 0;
          // close-range verification: persistent, high-confidence detections in most frames
          if (hits.length >= Math.max(3, 0.4 * frames) && meanS >= 0.62) {
            const mean = [0, 0];
            for (const h of hits) { mean[0] += h.p[0] / hits.length; mean[1] += h.p[1] / hits.length; }
            const lat = P['env.home_lat'] + (mean[1] - HOME[1]) / 111320;
            const lon = P['env.home_lon'] + (mean[0] - HOME[0]) / (111320 * Math.cos((P['env.home_lat'] * Math.PI) / 180));
            const tag = { header: core.header(), id: st.tags.length + 1, track: inv.id, position: [mean[0], mean[1], gz], latitude: lat, longitude: lon, confidence: Math.max(...hits.map((h) => h.s)), pos_std: e.pos_std, t };
            st.tags.push(tag);
            pubTag.publish(tag);
            pubTrackStatus.publish({ id: inv.id, status: 'survivor' });
            let aid = '';
            if (st.kits < P['mission.aid_kits']) { st.kits++; pubRelease.publish({}); aid = `; aid kit ${st.kits}/${P['mission.aid_kits']} released`; }
            event('info', `SURVIVOR CONFIRMED #${tag.id}: ${hits.length}/${Math.round(frames)} frames at ${(p[2] - gz).toFixed(0)} m AGL, conf ${tag.confidence.toFixed(2)}`, `Geo-tag ${lat.toFixed(6)}, ${lon.toFixed(6)} (±${(e.pos_std + 1).toFixed(1)} m) sent to GCS${aid}`);
          } else {
            st.rejected.push(inv.pos.slice());
            pubTrackStatus.publish({ id: inv.id, status: 'rejected' });
            event('info', `Candidate #${inv.id} not confirmed at close range (${hits.length}/${Math.round(frames)} frames, mean conf ${meanS.toFixed(2)})`, 'Classified as a false positive (debris or clutter); resuming search');
          }
          st.inv = null;
          setState('SEARCH', 'Investigation finished');
        }
        break;
      }

      case 'HOLD': {
        pubSp.publish({ mode: 'pos', pos: [st.holdPos[0], st.holdPos[1], capZ(st.holdPos[2])], speed: 2 });
        break;
      }

      case 'RTL': {
        const alt = capZ(st.rtlAlt ?? 25);
        const sp2 = st.rtlSpeed ? Math.min(speed, st.rtlSpeed) : speed;
        const dh = d2(p, HOME);
        if (dh > 3) {
          // climb first (slow horizontal) if well below the RTL altitude
          const rz = capZ(Math.max(alt, segClearance(p, HOME)));
          pubSp.publish({ mode: 'pos', pos: [HOME[0], HOME[1], rz], speed: p[2] < rz - 4 ? 1.5 : sp2 });
        } else startLand('At home', { x: HOME[0], y: HOME[1], tx: HOME[0], ty: HOME[1], name: 'Home pad' });
        break;
      }

      case 'LAND': case 'EMERGENCY_LAND': {
        const s = st.landSite;
        const dh = d2(p, [s.x, s.y]);
        if (dh > 2.5) {
          const z = Math.max(p[2], s.ground + 8);
          pubSp.publish({ mode: 'pos', pos: [s.x, s.y, capZ(z)], speed: st.state === 'EMERGENCY_LAND' ? 2.5 : speed });
        } else {
          pubSp.publish({ mode: 'land', pos: [s.x, s.y, s.ground], ground: s.ground, speed: 1 });
        }
        if (sub.fc && sub.fc.landed && sub.truth && sub.truth.landed) {
          const home = d2(p, HOME) < 15;
          if (home && st.completed) {
            setState('COMPLETE', 'Mission complete');
            event('info', 'Landed at home - mission complete', `${st.tags.length} survivor(s) geo-tagged, ${st.kits} aid kit(s) delivered, flight time ${((t - st.startT) / 60).toFixed(1)} min`);
          } else {
            setState('LANDED', `Landed (${st.landReason})`);
            event(home ? 'info' : 'warn', `Landed on ${s.name}`, home ? 'Disarmed. Swap battery / inspect, then restart' : 'Disarmed. Beacon on; recovery team needed at the reported position');
          }
        }
        break;
      }
    }
  }

  node.createTimer(0.1, step);
  node.createTimer(0.5, () => {
    pubState.publish({
      header: core.header(), state: st.state, reason: st.reason, wp_index: st.wpIdx, wp_total: st.wps.length,
      search_alt: st.searchAlt, tags: st.tags.length, kits_used: st.kits, deferred: st.deferred.length,
      hold_why: st.holdWhy, pass_recall: sub.est ? passRecall(st.searchAlt ?? core.params['mission.altitude']) : null,
      land_site: st.landSite, investigating: st.inv ? st.inv.id : null,
    });
  });

  return { node, reset, command, preflight, state: () => st };
}

function binom(n, k) {
  let r = 1;
  for (let i = 1; i <= k; i++) r = (r * (n - k + i)) / i;
  return r;
}

function normCdf(x) {
  const t = 1 / (1 + 0.2316419 * Math.abs(x));
  const d = 0.3989423 * Math.exp((-x * x) / 2);
  const p = d * t * (0.3193815 + t * (-0.3565638 + t * (1.781478 + t * (-1.821256 + t * 1.330274))));
  return x > 0 ? 1 - p : p;
}

export { AREA_CENTER };
