export type TetherState = 'ATTACHED' | 'DETACHED' | 'DOCKING';

export type MissionMode =
  | 'TETHERED'
  | 'UNTETHERED'
  | 'RETURN_DOCK'
  | 'STATION_KEEP'
  | 'DOCKING'
  | 'ABORT';

export interface Vec3 {
  x: number;
  y: number;
  z: number;
}

export interface Quat {
  x: number;
  y: number;
  z: number;
  w: number;
}

export interface Wrench {
  force: Vec3;
  torque: Vec3;
}

export interface ThrusterOutputs {
  fl: number;
  fr: number;
  rl: number;
  rr: number;
  vl: number;
  vr: number;
  limitN: number;
  derated: boolean;
}

export interface ThermalZones {
  cpu: number;
  esc: number;
  battery: number;
  max: number;
  peak: number;
  status: string;
}

export interface SonarReading {
  rangeM: number;
  valid: boolean;
  pingHz: number;
  fovRad: number;
  minRangeM: number;
  maxRangeM: number;
  status: string;
  hitPointRos: Vec3 | null;
}

export interface CameraReading {
  fps: number;
  lightLevel: number;
  framesRx: number;
  status: string;
}

export interface BuoyTelemetry {
  gpsStatus: 'FIX' | 'NO_FIX';
  gpsMode: 'BEACON' | 'EST_DRONE_LOC';
  covarianceM2: number;
  lat: number;
  lon: number;
  relayActive: boolean;
  relayLabel: string;
  txImg: number;
  txRng: number;
  tensionN: number;
  cableDistM: number;
  restLengthM: number;
  statusString: string;
}

export interface BodyState {
  pos: Vec3; // ROS world frame: +X east, +Y north, +Z up (water surface at z=0, floor at z=-4)
  vel: Vec3;
  yaw: number;
  pitch: number;
  roll: number;
  angVel: Vec3;
}

export interface ManualPilotInput {
  surge: number; // -1..1 (+X forward in body)
  sway: number; // -1..1 (+Y left in body)
  heave: number; // -1..1 (+Z up)
  yaw: number; // -1..1 (+CCW around Z)
  enabled: boolean;
}

export interface FaultInjection {
  leakDetected: boolean;
  rawBatteryPct: number;
  tempOffsetC: number;
  sonarStale: boolean;
  cameraStale: boolean;
  detachableTether: boolean;
  buoyGpsFix: boolean;
  obstacleActive: boolean;
}

export interface SimEvent {
  id: number;
  timeS: number;
  node: string;
  level: 'info' | 'warn' | 'error';
  message: string;
}

export interface SimSnapshot {
  simTimeS: number;
  paused: boolean;
  tetherState: TetherState;
  missionMode: MissionMode;
  drone: BodyState;
  buoy: BodyState;
  buoyOutletWorld: Vec3;
  dronePortWorld: Vec3;
  depthM: number;
  batteryFilteredPct: number;
  batterySagAllowancePct: number;
  thermalFault: boolean;
  safetyGateReason: string;
  autonomyWrench: Wrench;
  safeWrench: Wrench;
  thrusters: ThrusterOutputs;
  thermal: ThermalZones;
  sonar: SonarReading;
  camera: CameraReading;
  buoyLink: BuoyTelemetry;
  events: SimEvent[];
}

export const TANK_SPEC = {
  lengthX: 12.0, // [-6, +6]
  widthY: 8.0, // [-4, +4]
  floorZ: -4.0,
  surfaceZ: 0.0,
  waterDensity: 1000.0,
  airDensity: 1.2,
} as const;

export const DRONE_SPEC = {
  length: 0.61,
  width: 0.645,
  height: 0.24,
  massKg: 12.0,
  halfWidthM: 0.3225,
  ixx: 0.4735,
  iyy: 0.4297,
  izz: 0.7879,
  tetherPortOffset: { x: -0.12, y: 0.0, z: 0.12 },
  cameraOffset: { x: 0.305, y: 0.0, z: -0.05 },
  sonarOffset: { x: 0.305, y: 0.0, z: -0.09 },
  tetheredMaxN: 40.0,
  untetheredMaxN: 25.0,
} as const;

export const BUOY_SPEC = {
  radius: 0.22,
  height: 0.09,
  massKg: 2.0,
  mastHeight: 0.32,
  outletOffset: { x: 0.0, y: 0.0, z: -0.045 },
} as const;

export const TETHER_SPEC = {
  restLengthM: 1.5,
  springK: 35.0,
  dampingC: 75.0,
  maxTensionN: 180.0,
} as const;

export const OBSTACLE_SPEC = {
  pos: { x: 2.6, y: 0.0, z: -1.1 }, // ROS coords inside tank
  radius: 0.42,
  height: 2.4,
} as const;

export type CameraPreset = 'orbit' | 'chase' | 'top' | 'side' | 'buoy';
