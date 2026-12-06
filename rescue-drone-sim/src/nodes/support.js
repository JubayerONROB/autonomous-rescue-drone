// Support nodes: health_monitor (ESC telemetry -> /diagnostics), battery_monitor
// (energy-to-home prediction), telemetry_link (store-and-forward to the ground station),
// mission_planner (lawnmower coverage path sized from the camera footprint).

import { HOME } from '../sim/world.js';
import { ocvPerCell } from '../sim/battery.js';

const G = 9.81;

// ---------------------------------------------------------------- health_monitor
export function createHealthMonitor(core) {
  const node = core.createNode('health_monitor');
  const pub = node.createPublisher('/diagnostics', 'diagnostic_msgs/msg/DiagnosticArray');
  let health, lowSince;
  const reset = () => { health = [1, 1, 1, 1]; lowSince = [null, null, null, null]; };
  reset();
  node.createSubscription('/drone/esc_telemetry', 'mavros_msgs/msg/ESCTelemetry', (m) => {
    const t = node.now();
    m.esc.forEach((e, i) => {
      if (e.rpm_cmd < 2000) return; // not spinning meaningfully
      const h = Math.min(1, (e.rpm / e.rpm_cmd) ** 2);
      health[i] += (h - health[i]) * 0.3;
      if (health[i] < 0.85) { if (lowSince[i] === null) lowSince[i] = t; } else lowSince[i] = null;
    });
    let worst = 0;
    health.forEach((h, i) => { if (h < health[worst]) worst = i; });
    const persistent = lowSince[worst] !== null && t - lowSince[worst] > 0.6;
    const status = !persistent ? 'ok' : health[worst] < 0.15 ? 'failed' : 'degraded';
    pub.publish({ header: core.header(), motors: health.map((h) => ({ health: h })), motor_fault: status, worst_index: worst, worst_health: health[worst], esc_temp: m.esc.map((e) => e.temp) });
  });
  return { node, reset };
}

// ---------------------------------------------------------------- battery_monitor
export function hoverPower(P, mass, healthy = 4) {
  const rho = 101325 / (287.05 * (P['env.temperature'] + 273.15));
  const R = (P['airframe.prop_diameter'] * 0.0254) / 2;
  const A = Math.PI * R * R;
  const Ti = (mass * G) / healthy;
  return (healthy * Ti ** 1.5) / Math.sqrt(2 * rho * A) / (0.62 * 0.78) + 12 + P['airframe.avionics_power'];
}

export function createBatteryMonitor(core) {
  const node = core.createNode('battery_monitor');
  const pub = node.createPublisher('/battery/estimate', 'sim_msgs/msg/EnergyEstimate');
  let bat = null, est = null, fc = null, pAvg = null, lowV = null, fullWh = null, kits = 0, rEst = null;
  const reset = () => { bat = null; est = null; fc = null; pAvg = null; lowV = null; fullWh = null; kits = 0; rEst = null; };
  node.createSubscription('/drone/battery', 'sensor_msgs/msg/BatteryState', (m) => { bat = m; });
  node.createSubscription('/drone/odom_est', 'nav_msgs/msg/Odometry', (m) => { est = m; });
  node.createSubscription('/fc/status', 'sim_msgs/msg/FcStatus', (m) => { fc = m; });
  node.createSubscription('/payload/release', 'std_msgs/msg/Empty', () => { kits++; });

  node.createTimer(0.5, () => {
    if (!bat || !est) return;
    const P = core.params, t = node.now();
    const mass = P['airframe.mass'] - kits * P['mission.kit_mass'];
    if (fullWh === null) fullWh = bat.capacity_ah * bat.cells * 3.7;
    const airborne = fc && !fc.landed;
    const pHover = hoverPower(P, mass);
    if (airborne) pAvg = pAvg === null ? bat.power : pAvg + (bat.power - pAvg) * 0.03;
    const pCruise = Math.max(pHover, pAvg ?? pHover) * 1.08;

    const dx = HOME[0] - est.position[0], dy = HOME[1] - est.position[1];
    const d = Math.hypot(dx, dy);
    const vCmd = Math.min(P['control.max_speed'], 8);
    let vg = vCmd;
    if (fc && d > 1) {
      // max airspeed the airframe can hold at full tilt (drag = m g tan(tilt))
      const cq = 0.5 * 1.18 * P['airframe.drag_area'];
      const fmax = mass * G * Math.tan((P['airframe.max_tilt'] * Math.PI) / 180);
      const vAirMax = (-0.04 + Math.sqrt(0.0016 + 4 * cq * fmax)) / (2 * cq);
      const along = (fc.wind_est[0] * dx + fc.wind_est[1] * dy) / d; // + tailwind, - headwind
      const cross = Math.abs((fc.wind_est[0] * dy - fc.wind_est[1] * dx) / d);
      const airAlong = Math.sqrt(Math.max(0, vAirMax * vAirMax - cross * cross)); // crab angle
      vg = Math.min(vCmd, airAlong + along);
    }
    const tHome = vg > 0.5 ? d / vg : Infinity;
    const tDesc = Math.max(0, est.position[2] - HOME[2]) / P['control.max_descent'] + 12;
    const needWh = (pCruise * (tHome + tDesc)) / 3600;
    const reserveWh = (P['failsafe.rtl_reserve'] / 100) * fullWh;
    // online pack-resistance estimate: R = (Voc(SoC) - V) / I  (like ArduPilot's BATT resistance estimator)
    const vocNow = bat.cells * ocvPerCell(bat.percentage);
    if (bat.current > 3) {
      const r = Math.max(0.002, (vocNow - bat.voltage) / bat.current);
      rEst = rEst === null ? r : rEst + (r - rEst) * 0.05;
    }
    // usable energy until the loaded voltage hits the critical cell voltage at cruise current
    const iCruise = pCruise / Math.max(1, bat.voltage);
    const vocNeeded = bat.cells * P['failsafe.critical_voltage'] + iCruise * (rEst ?? 0.03);
    let socCut = 0;
    for (let x = 0; x <= 1; x += 0.005) { if (bat.cells * ocvPerCell(x) >= vocNeeded) { socCut = x; break; } }
    const usableWh = Math.max(0, bat.percentage - socCut) * bat.capacity_ah * bat.cells * 3.7;
    const availWh = usableWh - reserveWh;
    const cellV = bat.cell_voltage;
    if (airborne && cellV < P['failsafe.critical_voltage']) { if (lowV === null) lowV = t; } else lowV = null;
    let status = 'ok';
    if (airborne && availWh < needWh) status = 'rtl';
    if ((lowV !== null && t - lowV > 2) || bat.percentage < 0.04) status = 'critical';
    pub.publish({
      header: core.header(), need_wh: needWh, avail_wh: availWh, margin_wh: availWh - needWh, reserve_wh: reserveWh,
      endurance_s: (bat.remaining_wh / pCruise) * 3600, power_avg: pCruise, time_home_s: tHome + tDesc,
      ground_speed_home: vg, status, cell_voltage: cellV, hover_power: pHover, r_est: rEst, soc_cutoff: socCut,
    });
  });
  return { node, reset };
}

// ---------------------------------------------------------------- telemetry_link
export function createTelemetryLink(core) {
  const node = core.createNode('telemetry_link');
  const pubStatus = node.createPublisher('/telemetry/link_status', 'sim_msgs/msg/LinkStatus');
  const pubGcs = node.createPublisher('/gcs/inbox', 'sim_msgs/msg/GcsMessage');
  let st;
  const reset = () => { st = { connected: true, q: 1, lostSince: null, badSince: null, queue: [], delivered: 0, rssi: -50 }; };
  reset();
  node.createSubscription('/drone/radio_status', 'mavros_msgs/msg/RadioStatus', (m) => {
    const t = node.now();
    st.q = m.quality; st.rssi = m.rssi;
    if (st.connected) {
      if (m.quality < 0.12) { if (st.badSince === null) st.badSince = t; if (t - st.badSince > 1.5) { st.connected = false; st.lostSince = t; node.log('WARN', 'Telemetry link lost - buffering messages'); } }
      else st.badSince = null;
    } else if (m.quality > 0.25) {
      st.connected = true; st.badSince = null; st.lostSince = null;
      node.log('INFO', `Telemetry link restored - flushing ${st.queue.length} queued message(s)`);
    }
  });
  node.createSubscription('/rescue/survivors', 'sim_msgs/msg/GeoTag', (m) => { st.queue.push({ kind: 'geotag', msg: m, t: node.now() }); });
  node.createTimer(0.5, () => {
    const t = node.now();
    if (st.connected && st.queue.length) {
      for (const q of st.queue) { pubGcs.publish({ header: core.header(), kind: q.kind, msg: q.msg, latency: t - q.t }); st.delivered++; }
      st.queue = [];
    }
    pubStatus.publish({ header: core.header(), connected: st.connected, quality: st.q, rssi: st.rssi, lost_for: st.lostSince === null ? 0 : t - st.lostSince, queued: st.queue.length, delivered: st.delivered });
  });
  return { node, reset };
}

// ---------------------------------------------------------------- mission_planner
export const AREA_CENTER = [15, 5];

export function laneSpacing(P, altitude) {
  const hfov = (P['perception.hfov'] * Math.PI) / 180;
  const vfov = 2 * Math.atan(Math.tan(hfov / 2) * 0.75);
  const footprintNS = 2 * Math.max(1, altitude - 0.6) * Math.tan(vfov / 2);
  return Math.max(4, footprintNS * (1 - P['mission.overlap'] / 100));
}

export function lawnmower(P, altitude, fromY = null, startX = null) {
  const W = P['mission.area_width'], H = P['mission.area_height'];
  const x0 = AREA_CENTER[0] - W / 2, x1 = AREA_CENTER[0] + W / 2;
  const y0 = AREA_CENTER[1] - H / 2, y1 = AREA_CENTER[1] + H / 2;
  const sp = laneSpacing(P, altitude);
  const lanes = [];
  for (let y = y0 + Math.min(sp / 2, H / 2); y <= y1 - sp / 2 + 1e-6 || lanes.length === 0; y += sp) lanes.push(Math.min(y, y1));
  if (lanes[lanes.length - 1] < y1 - sp / 2 - 1e-6) lanes.push(y1 - sp / 2);
  let use = lanes;
  if (fromY !== null) use = lanes.filter((y) => y >= fromY - sp * 0.5);
  if (!use.length) return { waypoints: [], spacing: sp };
  let leftFirst = startX === null ? true : Math.abs(startX - x0) <= Math.abs(startX - x1);
  const wps = [];
  for (const y of use) {
    const a = leftFirst ? x0 : x1, b = leftFirst ? x1 : x0;
    wps.push({ x: a, y, z: altitude }, { x: b, y, z: altitude });
    leftFirst = !leftFirst;
  }
  return { waypoints: wps, spacing: sp, area: { x0, x1, y0, y1 } };
}

export function createMissionPlanner(core) {
  const node = core.createNode('mission_planner');
  const pub = node.createPublisher('/mission/waypoints', 'nav_msgs/msg/Path');
  node.createSubscription('/mission/plan_request', 'sim_msgs/msg/PlanRequest', (m) => {
    const plan = lawnmower(core.params, m.altitude, m.from_y ?? null, m.start_x ?? null);
    let len = 0;
    for (let i = 1; i < plan.waypoints.length; i++) len += Math.hypot(plan.waypoints[i].x - plan.waypoints[i - 1].x, plan.waypoints[i].y - plan.waypoints[i - 1].y);
    pub.publish({ header: core.header(), ...plan, length_m: len, replan: !!m.replan, altitude: m.altitude });
    node.log('INFO', `${m.replan ? 'Re-planned' : 'Planned'} ${plan.waypoints.length / 2} lanes @ ${m.altitude.toFixed(0)} m, spacing ${plan.spacing.toFixed(1)} m, ${len.toFixed(0)} m path`);
  });
  return { node, reset: () => {} };
}
