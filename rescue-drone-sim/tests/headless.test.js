// Headless scenario tests: fly the whole stack without a browser.
// Run: npm test
import { SimApp } from '../src/app.js';
import { HOME } from '../src/sim/world.js';

let failed = 0;
function check(name, cond, info = '') {
  console.log(`${cond ? '  PASS' : '  FAIL'}  ${name}${info ? '  (' + info + ')' : ''}`);
  if (!cond) failed++;
}

function run(name, setup, seconds, verbose = false) {
  const app = new SimApp(7);
  for (const [k, v] of Object.entries(setup.params || {})) app.core.setParam(k, v);
  app.reset();
  const events = [];
  app.core.topics.get('/mission/events').subs.push({ node: 'test', cb: (e) => { events.push(e); if (verbose) console.log(`    [${e.t.toFixed(1)}s] ${e.severity.toUpperCase()} ${e.problem} -> ${e.action}`); } });
  app.step(100);
  app.command('start');
  const t0 = Date.now();
  for (let t = 0; t < seconds; t += 1) {
    if (setup.at) for (const [time, fn] of setup.at) if (Math.abs(t - time) < 0.5) fn(app);
    app.step(100);
    const st = app.mission.state;
    if (['COMPLETE', 'LANDED', 'CRASHED'].includes(st) && t > 5) break;
  }
  const s = app.sim.s;
  console.log(`\n${name}: state=${app.mission.state} t=${app.core.time.toFixed(0)}s, tags=${app.mission.tags.length}, ` +
    `battery=${(app.sim.battery.soc() * 100).toFixed(0)}%, pos=(${s.p.map((x) => x.toFixed(1)).join(', ')}), wall=${Date.now() - t0} ms` + (s.crashed ? `, CRASH: ${s.crashReason}` : ''));
  return { app, events };
}

// 1. Nominal mission, no random faults
{
  const { app, events } = run('Nominal', { params: { 'env.random_faults': false } }, 1500, true);
  check('completes mission', app.mission.state === 'COMPLETE', app.mission.state);
  check('no crash', !app.sim.s.crashed);
  check('finds survivors', app.mission.tags.length >= 3, `${app.mission.tags.length} tags`);
  check('lands at home', Math.hypot(app.sim.s.p[0] - HOME[0], app.sim.s.p[1] - HOME[1]) < 5);
  const errs = app.mission.tags.map((g) => {
    const near = app.sim.world.survivors.reduce((b, s) => Math.min(b, Math.hypot(s.x - g.position[0], s.y - g.position[1])), 1e9);
    return near;
  });
  check('geo-tags within 6 m of a real survivor', errs.every((e) => e < 6), errs.map((e) => e.toFixed(1)).join(','));
}

// 2. Motor degradation mid-search -> RTL at reduced speed
{
  const { app, events } = run('Motor degraded', { params: { 'env.random_faults': false }, at: [[60, (a) => a.faults.inject('motor_degraded')]] }, 900, true);
  check('motor fault detected', events.some((e) => /Motor \d degraded/.test(e.problem)));
  check('no crash', !app.sim.s.crashed, app.sim.s.crashReason);
}

// 3. GPS loss without optical flow -> hold, then failsafe land
{
  const { app, events } = run('GPS loss', { params: { 'env.random_faults': false, 'failsafe.gps_timeout': 6 }, at: [[50, (a) => { a.faults.inject('gps_loss'); a.faults.active.find((x) => x.id === 'gps_loss').until = a.core.time + 200; }]] }, 300, true);
  check('GPS loss handled', events.some((e) => /GPS fix lost/.test(e.problem)));
  check('EKF failsafe land', events.some((e) => /GPS still lost/.test(e.problem)));
}

// 4. Low battery forces smart RTL
{
  const { app, events } = run('Low battery', { params: { 'env.random_faults': false, 'battery.initial_soc': 45 } }, 1200, true);
  check('RTL due to energy', events.some((e) => /Battery: .* Wh usable/.test(e.problem)));
  check('lands safely', ['LANDED', 'COMPLETE'].includes(app.mission.state) && !app.sim.s.crashed, app.mission.state);
}

// 5. Without LiDAR the tower is a hazard; with LiDAR an unmapped obstacle is avoided
{
  const { app, events } = run('Unmapped obstacle', { params: { 'env.random_faults': false }, at: [[45, (a) => a.faults.inject('obstacle')]] }, 400, true);
  check('obstacle avoided (no crash)', !app.sim.s.crashed, app.sim.s.crashReason);
}

// 6. Compass interference -> GSF
{
  const { app, events } = run('Compass', { params: { 'env.random_faults': false }, at: [[50, (a) => a.faults.inject('compass')]] }, 200, true);
  check('compass fault detected', events.some((e) => /Compass disagrees/.test(e.problem)));
  check('no crash', !app.sim.s.crashed, app.sim.s.crashReason);
}

// 7. Random faults soak
{
  const { app, events } = run('Random faults soak', { params: { 'env.random_faults': true, 'env.fault_rate': 30 } }, 1500, true);
  check('soak ran', true, `${events.length} events, state ${app.mission.state}`);
}

console.log(failed ? `\n${failed} check(s) failed` : '\nAll checks passed');
process.exit(failed ? 1 : 0);
