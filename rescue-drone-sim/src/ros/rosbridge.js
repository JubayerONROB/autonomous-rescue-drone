// Optional bridge to a real ROS 2 graph using the rosbridge v2 JSON protocol
// (ros2 launch rosbridge_server rosbridge_websocket_launch.xml  ->  ws://localhost:9090).
// The simulator republishes a strictly-typed subset of its topics under /sim/...
// and listens on /rescue/cmd (std_msgs/String) for commands: start, pause, rtl, land, hold, resume.

const OUT = {
  '/drone/odom_est': {
    out: '/sim/drone/pose', type: 'geometry_msgs/msg/PoseStamped',
    conv: (m) => ({
      header: m.header,
      pose: {
        position: { x: m.position[0], y: m.position[1], z: m.position[2] },
        orientation: yawQuat(m.yaw),
      },
    }),
  },
  '/drone/gps/fix': {
    out: '/sim/drone/gps/fix', type: 'sensor_msgs/msg/NavSatFix',
    conv: (m) => ({
      header: m.header,
      status: { status: m.fix ? 0 : -1, service: 1 },
      latitude: m.latitude, longitude: m.longitude, altitude: m.altitude,
      position_covariance: [m.hacc ** 2, 0, 0, 0, m.hacc ** 2, 0, 0, 0, (2 * m.hacc) ** 2],
      position_covariance_type: 2,
    }),
  },
  '/drone/battery': {
    out: '/sim/drone/battery', type: 'sensor_msgs/msg/BatteryState',
    conv: (m) => ({
      header: m.header, voltage: m.voltage, current: -m.current, charge: m.remaining_ah,
      capacity: m.capacity_ah, design_capacity: m.capacity_ah, percentage: m.percentage,
      power_supply_status: 2, power_supply_health: m.health === 'ok' ? 1 : 0,
      power_supply_technology: 3, present: true,
    }),
  },
  '/mission/state': {
    out: '/sim/mission/state', type: 'std_msgs/msg/String',
    conv: (m) => ({ data: JSON.stringify({ state: m.state, reason: m.reason, waypoint: m.wp_index }) }),
  },
  '/rescue/survivors': {
    out: '/sim/rescue/survivors', type: 'geometry_msgs/msg/PointStamped',
    conv: (m) => ({ header: m.header, point: { x: m.position[0], y: m.position[1], z: m.position[2] } }),
  },
};

function yawQuat(yaw) {
  return { x: 0, y: 0, z: Math.sin(yaw / 2), w: Math.cos(yaw / 2) };
}

export class RosBridgeClient {
  constructor(core, onStatus) {
    this.core = core;
    this.ws = null;
    this.onStatus = onStatus || (() => {});
    this.lastSent = {};
    this.minPeriod = 0.1; // 10 Hz throttle per topic (sim time)
    this._tap = (name, _type, msg) => this._forward(name, msg);
  }

  connect(url) {
    this.disconnect();
    let ws;
    try { ws = new WebSocket(url); } catch (e) { this.onStatus('error', String(e)); return; }
    this.ws = ws;
    this.onStatus('connecting', url);
    ws.onopen = () => {
      for (const d of Object.values(OUT)) ws.send(JSON.stringify({ op: 'advertise', topic: d.out, type: d.type }));
      ws.send(JSON.stringify({ op: 'subscribe', topic: '/rescue/cmd', type: 'std_msgs/msg/String' }));
      this.core.taps.add(this._tap);
      this.onStatus('connected', url);
    };
    ws.onmessage = (ev) => {
      let m; try { m = JSON.parse(ev.data); } catch { return; }
      if (m.op === 'publish' && m.topic === '/rescue/cmd') {
        this.core.publish('/rescue/cmd', { data: String(m.msg?.data ?? '') });
      }
    };
    ws.onerror = () => this.onStatus('error', 'WebSocket error – is rosbridge_server running?');
    ws.onclose = () => { this.core.taps.delete(this._tap); if (this.ws === ws) { this.ws = null; this.onStatus('disconnected', url); } };
  }

  disconnect() {
    if (this.ws) { const w = this.ws; this.ws = null; this.core.taps.delete(this._tap); w.close(); }
  }

  _forward(name, msg) {
    const d = OUT[name];
    if (!d || !this.ws || this.ws.readyState !== 1) return;
    const t = this.core.now();
    if (name !== '/rescue/survivors' && t - (this.lastSent[name] ?? -1) < this.minPeriod) return;
    this.lastSent[name] = t;
    this.ws.send(JSON.stringify({ op: 'publish', topic: d.out, msg: d.conv(msg) }));
  }
}

export const BRIDGED_TOPICS = Object.entries(OUT).map(([k, v]) => ({ from: k, to: v.out, type: v.type }));
