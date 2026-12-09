// Minimal in-browser ROS 2-style middleware: nodes, typed topics (pub/sub),
// timers driven by simulated time, a parameter server with /parameter_events,
// /rosout logging and introspection (topic rates, graph) for the UI.

export class RosCore {
  constructor() {
    this.time = 0;
    this.topics = new Map();
    this.nodes = new Map();
    this.timers = [];
    this.params = {};
    this.paramListeners = new Set();
    this.taps = new Set(); // global listeners (bridge, UI)
  }

  now() { return this.time; }

  stamp() {
    const sec = Math.floor(this.time);
    return { sec, nanosec: Math.floor((this.time - sec) * 1e9) };
  }

  header(frame_id = 'map') { return { stamp: this.stamp(), frame_id }; }

  _topic(name, type) {
    let t = this.topics.get(name);
    if (!t) {
      t = { name, type: type || '', subs: [], pubs: new Set(), count: 0, last: null, times: [] };
      this.topics.set(name, t);
    }
    if (type && !t.type) t.type = type;
    return t;
  }

  createNode(name) {
    const n = new RosNode(this, name);
    this.nodes.set(name, n);
    return n;
  }

  publish(name, msg) {
    const t = this.topics.get(name);
    if (!t) return;
    t.count++;
    t.last = msg;
    t.times.push(this.time);
    while (t.times.length && t.times[0] < this.time - 2) t.times.shift();
    for (const s of t.subs) s.cb(msg);
    for (const tap of this.taps) tap(name, t.type, msg);
  }

  hz(name) {
    const t = this.topics.get(name);
    if (!t || t.times.length < 2) return 0;
    const span = Math.min(2, this.time - t.times[0]);
    return span > 0 ? t.times.length / span : 0;
  }

  // ---- parameter server ----
  declareParams(obj) { Object.assign(this.params, obj); }
  getParam(key) { return this.params[key]; }
  setParam(key, value) {
    const old = this.params[key];
    if (old === value) return;
    this.params[key] = value;
    for (const l of this.paramListeners) l(key, value, old);
    this.publish('/parameter_events', { stamp: this.stamp(), node: '/param_server', changed_parameters: [{ name: key, value }] });
  }
  onParam(cb) { this.paramListeners.add(cb); return () => this.paramListeners.delete(cb); }

  // ---- time ----
  addTimer(node, period, cb) {
    const t = { node, period, cb, next: this.time + period };
    this.timers.push(t);
    return t;
  }

  /** Advance simulated time by dt and fire due timers (in registration order). */
  spinOnce(dt) {
    this.time += dt;
    const eps = 1e-9;
    for (const t of this.timers) {
      if (t.next <= this.time + eps) {
        t.cb(t.period);
        t.next += t.period;
        if (t.next <= this.time + eps) t.next = this.time + t.period; // skip if far behind
      }
    }
  }

  reset() {
    this.time = 0;
    for (const t of this.timers) t.next = t.period;
    for (const t of this.topics.values()) { t.count = 0; t.last = null; t.times = []; }
  }

  graph() {
    const edges = [];
    for (const t of this.topics.values()) {
      for (const p of t.pubs) for (const s of t.subs) edges.push({ from: p, topic: t.name, to: s.node });
    }
    return { nodes: [...this.nodes.keys()], topics: [...this.topics.values()], edges };
  }
}

export class RosNode {
  constructor(core, name) {
    this.core = core;
    this.name = name;
  }
  createPublisher(topic, type) {
    const t = this.core._topic(topic, type);
    t.pubs.add(this.name);
    return { topic, publish: (msg) => this.core.publish(topic, msg) };
  }
  createSubscription(topic, type, cb) {
    const t = this.core._topic(topic, type);
    t.subs.push({ node: this.name, cb });
  }
  createTimer(period, cb) { return this.core.addTimer(this.name, period, cb); }
  param(key) { return this.core.getParam(key); }
  now() { return this.core.now(); }
  log(level, text) {
    this.core.publish('/rosout', { stamp: this.core.stamp(), level, name: this.name, msg: text });
  }
}

// Shared /rosout publisher registration so the topic shows up in the graph.
export function registerRosout(core) {
  core._topic('/rosout', 'rcl_interfaces/msg/Log');
  core._topic('/parameter_events', 'rcl_interfaces/msg/ParameterEvent');
}
