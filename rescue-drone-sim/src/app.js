// Composition root - the equivalent of a ROS launch file. DOM-free so it also runs headless.

import { RosCore, registerRosout } from './ros/rosCore.js';
import { defaultParams } from './params.js';
import { Simulator } from './sim/simulator.js';
import { FaultInjector } from './sim/faults.js';
import { createStateEstimator } from './nodes/stateEstimator.js';
import { createFlightController } from './nodes/flightController.js';
import { createObstacleAvoidance } from './nodes/obstacleAvoidance.js';
import { createPerception } from './nodes/perception.js';
import { createHealthMonitor, createBatteryMonitor, createTelemetryLink, createMissionPlanner } from './nodes/support.js';
import { createMissionExecutive } from './nodes/missionExecutive.js';

export const DT = 0.01; // 100 Hz simulation step

export class SimApp {
  constructor(seed = 7) {
    this.core = new RosCore();
    registerRosout(this.core);
    this.core.declareParams(defaultParams());
    this.seed = seed;
    this.sim = new Simulator(this.core, seed);
    this.faults = new FaultInjector(this.core, this.sim);
    this.nodes = {
      estimator: createStateEstimator(this.core),
      planner: createMissionPlanner(this.core),
      perception: createPerception(this.core, this.sim.world),
      health: createHealthMonitor(this.core),
      battery: createBatteryMonitor(this.core),
      telemetry: createTelemetryLink(this.core),
      avoidance: createObstacleAvoidance(this.core),
      mission: null,
      fc: createFlightController(this.core),
    };
    this.nodes.mission = createMissionExecutive(this.core, this.sim.world);
    this.cmdPub = this.core.createNode('gcs_operator').createPublisher('/rescue/cmd', 'std_msgs/msg/String');

    // Re-initialise the battery when its parameters change on the ground
    this.core.onParam((k) => {
      if (k.startsWith('battery.') || k === 'env.temperature') {
        if (this.sim.s.landed && !this.sim.s.armed) this.sim.battery.reset(this.core.params);
      }
    });
  }

  command(c) { this.cmdPub.publish({ data: c }); }

  reset(seed = this.seed) {
    this.seed = seed;
    this.sim.world.seed = seed;
    this.core.reset();
    this.sim.reset();
    this.faults.reset();
    for (const n of Object.values(this.nodes)) n.reset();
  }

  step(n = 1) { for (let i = 0; i < n; i++) this.core.spinOnce(DT); }

  get mission() { return this.nodes.mission.state(); }
}
