// Parameter schema for the ROS-style parameter server.
// Defaults are based on the reference hardware in
// github.com/JubayerONROB/autonomous-rescue-drone (Pixhawk 2.4.8 + RPi 4B, Pi Cam v2,
// YOLOv8n @ ~5 FPS, LiPo quad). Values that the repo does not specify (mass, battery
// size, gains...) are typical numbers for a 450-class quadcopter.

export const PARAM_GROUPS = [
  { id: 'airframe', label: 'Airframe' },
  { id: 'battery', label: 'Battery' },
  { id: 'control', label: 'Controller (PID)' },
  { id: 'sensors', label: 'Sensors' },
  { id: 'perception', label: 'Perception (YOLOv8)' },
  { id: 'mission', label: 'Mission' },
  { id: 'failsafe', label: 'Failsafes' },
  { id: 'environment', label: 'Environment' },
];

// type: 'num' (slider) | 'bool' | 'enum'
export const PARAM_SCHEMA = [
  // ---- Airframe ----
  { key: 'airframe.mass', group: 'airframe', label: 'Take-off mass', unit: 'kg', min: 0.6, max: 4, step: 0.05, value: 1.6, desc: 'Frame + battery + payload. Heavier = more power, less endurance.' },
  { key: 'airframe.motor_max_thrust', group: 'airframe', label: 'Max thrust per motor', unit: 'N', min: 3, max: 20, step: 0.1, value: 8.5, desc: 'Static thrust of one motor/prop at full throttle.' },
  { key: 'airframe.prop_diameter', group: 'airframe', label: 'Propeller diameter', unit: 'in', min: 5, max: 15, step: 0.5, value: 10, desc: 'Bigger props = more efficient hover (momentum theory).' },
  { key: 'airframe.drag_area', group: 'airframe', label: 'Drag area Cd·A', unit: 'm²', min: 0.01, max: 0.2, step: 0.005, value: 0.05, desc: 'Aerodynamic drag area. Sets how wind pushes the drone.' },
  { key: 'airframe.max_tilt', group: 'airframe', label: 'Max tilt angle', unit: '°', min: 10, max: 50, step: 1, value: 30, desc: 'Attitude limit (ANGLE_MAX). Limits how hard it can fight wind.' },
  { key: 'airframe.attitude_tau', group: 'airframe', label: 'Attitude time constant', unit: 's', min: 0.05, max: 0.6, step: 0.01, value: 0.15, desc: 'How fast the inner attitude loop follows commands.' },
  { key: 'airframe.avionics_power', group: 'airframe', label: 'Avionics power (Pi+FC+radio)', unit: 'W', min: 2, max: 30, step: 1, value: 9, desc: 'Raspberry Pi 4B + Pixhawk + telemetry + camera.' },

  // ---- Battery ----
  { key: 'battery.cells', group: 'battery', label: 'LiPo cells (S)', unit: 'S', min: 2, max: 6, step: 1, value: 4, desc: 'Series cell count. Nominal 3.7 V/cell.' },
  { key: 'battery.capacity', group: 'battery', label: 'Capacity', unit: 'mAh', min: 1000, max: 16000, step: 100, value: 5200, desc: 'Rated capacity.' },
  { key: 'battery.internal_resistance', group: 'battery', label: 'Pack resistance', unit: 'mΩ', min: 5, max: 150, step: 1, value: 28, desc: 'Causes voltage sag under load. Rises as packs age.' },
  { key: 'battery.initial_soc', group: 'battery', label: 'Initial charge', unit: '%', min: 10, max: 100, step: 1, value: 100, desc: 'State of charge at take-off.' },

  // ---- Controller ----
  { key: 'control.pos_kp', group: 'control', label: 'Position P', unit: '1/s', min: 0.1, max: 3, step: 0.05, value: 0.9, desc: 'Position error → velocity setpoint.' },
  { key: 'control.vel_kp', group: 'control', label: 'Velocity P', unit: '1/s', min: 0.2, max: 6, step: 0.1, value: 2.2, desc: 'Velocity error → acceleration.' },
  { key: 'control.vel_ki', group: 'control', label: 'Velocity I', unit: '1/s²', min: 0, max: 3, step: 0.05, value: 0.6, desc: 'Removes steady error (e.g. constant wind).' },
  { key: 'control.vel_kd', group: 'control', label: 'Velocity D', unit: '', min: 0, max: 1, step: 0.01, value: 0.05, desc: 'Damping on velocity error.' },
  { key: 'control.alt_kp', group: 'control', label: 'Altitude P', unit: '1/s', min: 0.2, max: 3, step: 0.05, value: 1.0, desc: 'Altitude error → climb rate.' },
  { key: 'control.max_speed', group: 'control', label: 'Max horizontal speed', unit: 'm/s', min: 1, max: 20, step: 0.5, value: 6, desc: 'WPNAV_SPEED. Faster = more motion blur on camera.' },
  { key: 'control.max_climb', group: 'control', label: 'Max climb rate', unit: 'm/s', min: 0.5, max: 6, step: 0.1, value: 2.5, desc: '' },
  { key: 'control.max_descent', group: 'control', label: 'Max descent rate', unit: 'm/s', min: 0.3, max: 4, step: 0.1, value: 1.5, desc: '' },

  // ---- Sensors ----
  { key: 'sensors.gps_noise', group: 'sensors', label: 'GPS horizontal noise σ', unit: 'm', min: 0.1, max: 6, step: 0.1, value: 1.2, desc: 'Typical uBlox M8N ≈ 1–2.5 m.' },
  { key: 'sensors.gps_rate', group: 'sensors', label: 'GPS rate', unit: 'Hz', min: 1, max: 20, step: 1, value: 5, desc: '' },
  { key: 'sensors.imu_noise', group: 'sensors', label: 'Accelerometer noise σ', unit: 'm/s²', min: 0.01, max: 1, step: 0.01, value: 0.12, desc: 'Includes vibration.' },
  { key: 'sensors.baro_noise', group: 'sensors', label: 'Barometer noise σ', unit: 'm', min: 0.05, max: 3, step: 0.05, value: 0.4, desc: '' },
  { key: 'sensors.optical_flow', group: 'sensors', label: 'Optical-flow / VIO fitted', type: 'bool', value: false, desc: 'Lets the drone navigate without GPS (repo future work).' },
  { key: 'sensors.lidar', group: 'sensors', label: 'Obstacle LiDAR fitted', type: 'bool', value: true, desc: 'The repo hardware has none (future work). Turn off to see what happens.' },
  { key: 'sensors.lidar_range', group: 'sensors', label: 'LiDAR range', unit: 'm', min: 4, max: 40, step: 1, value: 18, desc: '' },

  // ---- Perception ----
  { key: 'perception.fps', group: 'perception', label: 'Inference rate', unit: 'FPS', min: 1, max: 30, step: 1, value: 5, desc: 'YOLOv8n on RPi 4B ≈ 5 FPS (repo benchmark).' },
  { key: 'perception.conf_threshold', group: 'perception', label: 'Confidence threshold', unit: '', min: 0.1, max: 0.9, step: 0.01, value: 0.45, desc: 'Lower = more recall, more false alarms.' },
  { key: 'perception.hfov', group: 'perception', label: 'Camera horizontal FOV', unit: '°', min: 30, max: 120, step: 1, value: 62, desc: 'Pi Camera v2 = 62.2°.' },
  { key: 'perception.image_width', group: 'perception', label: 'Inference width', unit: 'px', min: 320, max: 1280, step: 32, value: 640, desc: 'YOLO input size. Larger = small targets easier, slower.' },
  { key: 'perception.confirm_hits', group: 'perception', label: 'Hits to confirm a track', unit: '', min: 1, max: 10, step: 1, value: 3, desc: 'Centroid tracker needs N detections before geo-tagging.' },
  { key: 'perception.thermal', group: 'perception', label: 'Thermal camera', type: 'bool', value: false, desc: 'Repo future work. Works in darkness and smoke.' },

  // ---- Mission ----
  { key: 'mission.altitude', group: 'mission', label: 'Search altitude', unit: 'm', min: 8, max: 80, step: 1, value: 25, desc: 'Higher covers more ground but survivors get fewer pixels.' },
  { key: 'mission.overlap', group: 'mission', label: 'Lane overlap', unit: '%', min: 0, max: 70, step: 5, value: 25, desc: 'Sideways overlap between camera footprints.' },
  { key: 'mission.area_width', group: 'mission', label: 'Search area width (E-W)', unit: 'm', min: 40, max: 220, step: 10, value: 180, desc: '' },
  { key: 'mission.area_height', group: 'mission', label: 'Search area height (N-S)', unit: 'm', min: 40, max: 180, step: 10, value: 140, desc: '' },
  { key: 'mission.investigate_alt', group: 'mission', label: 'Investigate altitude', unit: 'm', min: 4, max: 30, step: 1, value: 10, desc: 'Descends here to confirm a detection.' },
  { key: 'mission.hover_time', group: 'mission', label: 'Hover over survivor', unit: 's', min: 2, max: 30, step: 1, value: 6, desc: '' },
  { key: 'mission.aid_kits', group: 'mission', label: 'Aid kits on board', unit: '', min: 0, max: 4, step: 1, value: 2, desc: 'Dropped onto confirmed survivors (mass decreases).' },
  { key: 'mission.kit_mass', group: 'mission', label: 'Aid kit mass', unit: 'kg', min: 0.05, max: 0.6, step: 0.05, value: 0.2, desc: '' },
  { key: 'mission.adaptive', group: 'mission', label: 'Adaptive search', type: 'bool', value: true, desc: 'Lower and slow down when detection quality drops (rain, dark).' },

  // ---- Failsafes ----
  { key: 'failsafe.rtl_reserve', group: 'failsafe', label: 'Battery reserve for RTL', unit: '%', min: 0, max: 50, step: 1, value: 20, desc: 'Extra margin on top of the predicted energy to fly home.' },
  { key: 'failsafe.critical_voltage', group: 'failsafe', label: 'Critical cell voltage', unit: 'V/cell', min: 3.0, max: 3.6, step: 0.01, value: 3.35, desc: 'Below this (under load): land immediately.' },
  { key: 'failsafe.gps_timeout', group: 'failsafe', label: 'GPS loss timeout', unit: 's', min: 1, max: 30, step: 1, value: 8, desc: 'Hold on dead-reckoning this long before landing.' },
  { key: 'failsafe.gcs_timeout', group: 'failsafe', label: 'Telemetry loss timeout', unit: 's', min: 2, max: 60, step: 1, value: 15, desc: 'FS_GCS_TIMEOUT.' },
  { key: 'failsafe.gcs_action', group: 'failsafe', label: 'Telemetry-loss action', type: 'enum', options: ['continue', 'rtl', 'land'], value: 'continue', desc: 'Survivor search often continues autonomously and re-sends tags later.' },
  { key: 'failsafe.max_wind', group: 'failsafe', label: 'Max operating wind', unit: 'm/s', min: 4, max: 25, step: 0.5, value: 12, desc: 'Above this estimated wind: abort to home.' },
  { key: 'failsafe.geofence_alt', group: 'failsafe', label: 'Geofence max altitude', unit: 'm', min: 30, max: 150, step: 5, value: 100, desc: '' },

  // ---- Environment ----
  { key: 'env.wind_speed', group: 'environment', label: 'Mean wind speed', unit: 'm/s', min: 0, max: 20, step: 0.5, value: 3, desc: 'At 10 m height. Power-law shear with altitude.' },
  { key: 'env.wind_dir', group: 'environment', label: 'Wind from', unit: '°', min: 0, max: 359, step: 1, value: 220, desc: 'Meteorological direction (0 = from north).' },
  { key: 'env.gust', group: 'environment', label: 'Turbulence intensity', unit: '', min: 0, max: 1, step: 0.05, value: 0.25, desc: '' },
  { key: 'env.rain', group: 'environment', label: 'Rain intensity', unit: '', min: 0, max: 1, step: 0.05, value: 0, desc: 'Lens droplets, radio fade, extra drag.' },
  { key: 'env.daylight', group: 'environment', label: 'Daylight', unit: '', min: 0, max: 1, step: 0.05, value: 1, desc: '0 = night. RGB detection depends on light.' },
  { key: 'env.temperature', group: 'environment', label: 'Air temperature', unit: '°C', min: -10, max: 45, step: 1, value: 30, desc: 'Cold reduces LiPo capacity; heat thins the air.' },
  { key: 'env.gcs_range', group: 'environment', label: 'Telemetry radio range', unit: 'm', min: 100, max: 3000, step: 50, value: 900, desc: '915 MHz SiK radio in a cluttered flood zone.' },
  { key: 'env.random_faults', group: 'environment', label: 'Random real-life problems', type: 'bool', value: true, desc: 'Inject faults at random during the mission.' },
  { key: 'env.fault_rate', group: 'environment', label: 'Mean time between problems', unit: 's', min: 15, max: 300, step: 5, value: 60, desc: '' },
  { key: 'env.home_lat', group: 'environment', label: 'Home latitude', unit: '°', min: -90, max: 90, step: 0.0001, value: 24.8949, desc: 'Default: Sylhet, Bangladesh (2024 floods).' },
  { key: 'env.home_lon', group: 'environment', label: 'Home longitude', unit: '°', min: -180, max: 180, step: 0.0001, value: 91.8687, desc: '' },
];

export function defaultParams() {
  const o = {};
  for (const p of PARAM_SCHEMA) o[p.key] = p.value;
  return o;
}

export const PRESETS = {
  'Repo hardware (no LiDAR)': { 'sensors.lidar': false, 'perception.thermal': false, 'sensors.optical_flow': false },
  'Calm day': { 'env.wind_speed': 1.5, 'env.gust': 0.1, 'env.rain': 0, 'env.daylight': 1, 'env.random_faults': false },
  'Monsoon storm': { 'env.wind_speed': 7.5, 'env.gust': 0.5, 'env.rain': 0.6, 'env.daylight': 0.6, 'env.fault_rate': 45 },
  'Night search': { 'env.daylight': 0.08, 'env.wind_speed': 2, 'env.rain': 0 },
  'Overloaded drone': { 'airframe.mass': 2.3, 'mission.aid_kits': 4, 'mission.kit_mass': 0.25, 'battery.capacity': 4000 },
  'Aged battery': { 'battery.internal_resistance': 60, 'battery.initial_soc': 75, 'env.temperature': 8 },
  'Night search + thermal': { 'env.daylight': 0.08, 'perception.thermal': true, 'env.wind_speed': 2 },
  'Reset to defaults': null,
};
