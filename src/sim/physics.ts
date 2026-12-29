import {
  BUOY_SPEC,
  BodyState,
  DRONE_SPEC,
  FaultInjection,
  ManualPilotInput,
  MissionMode,
  OBSTACLE_SPEC,
  SimEvent,
  SimSnapshot,
  TANK_SPEC,
  TETHER_SPEC,
  TetherState,
  ThrusterOutputs,
  Vec3,
  Wrench,
} from './types';

function clamp(v: number, lo: number, hi: number): number {
  return Math.max(lo, Math.min(hi, v));
}

function zeroWrench(): Wrench {
  return {
    force: { x: 0, y: 0, z: 0 },
    torque: { x: 0, y: 0, z: 0 },
  };
}

function rotateByEuler(v: Vec3, roll: number, pitch: number, yaw: number): Vec3 {
  const cr = Math.cos(roll);
  const sr = Math.sin(roll);
  const cp = Math.cos(pitch);
  const sp = Math.sin(pitch);
  const cy = Math.cos(yaw);
  const sy = Math.sin(yaw);

  // ZYX intrinsic rotation (yaw, pitch, roll)
  const r00 = cy * cp;
  const r01 = cy * sp * sr - sy * cr;
  const r02 = cy * sp * cr + sy * sr;
  const r10 = sy * cp;
  const r11 = sy * sp * sr + cy * cr;
  const r12 = sy * sp * cr - cy * sr;
  const r20 = -sp;
  const r21 = cp * sr;
  const r22 = cp * cr;

  return {
    x: r00 * v.x + r01 * v.y + r02 * v.z,
    y: r10 * v.x + r11 * v.y + r12 * v.z,
    z: r20 * v.x + r21 * v.y + r22 * v.z,
  };
}

function cross(a: Vec3, b: Vec3): Vec3 {
  return {
    x: a.y * b.z - a.z * b.y,
    y: a.z * b.x - a.x * b.z,
    z: a.x * b.y - a.y * b.x,
  };
}

/** Ray-vs-box (tank walls) + optional cylindrical test target for real sonar range. */
function computeSonarRange(
  origin: Vec3,
  dir: Vec3,
  obstacleActive: boolean,
): { rangeM: number; hitPoint: Vec3 | null } {
  let bestT = 30.0;
  let hit = false;

  const halfX = TANK_SPEC.lengthX * 0.5 - 0.1;
  const halfY = TANK_SPEC.widthY * 0.5 - 0.1;
  const minZ = TANK_SPEC.floorZ + 0.1;
  const maxZ = TANK_SPEC.surfaceZ;

  // Plane intersections for tank walls
  const planes: Array<[number, number]> = [];
  if (Math.abs(dir.x) > 1e-6) {
    planes.push([(halfX - origin.x) / dir.x, 1]);
    planes.push([(-halfX - origin.x) / dir.x, 1]);
  }
  if (Math.abs(dir.y) > 1e-6) {
    planes.push([(halfY - origin.y) / dir.y, 1]);
    planes.push([(-halfY - origin.y) / dir.y, 1]);
  }
  if (Math.abs(dir.z) > 1e-6) {
    planes.push([(minZ - origin.z) / dir.z, 1]);
    planes.push([(maxZ - origin.z) / dir.z, 1]);
  }
  for (const [t] of planes) {
    if (t > 0.05 && t < bestT) {
      const px = origin.x + dir.x * t;
      const py = origin.y + dir.y * t;
      const pz = origin.z + dir.z * t;
      if (
        px >= -halfX - 0.02 &&
        px <= halfX + 0.02 &&
        py >= -halfY - 0.02 &&
        py <= halfY + 0.02 &&
        pz >= minZ - 0.02 &&
        pz <= maxZ + 0.02
      ) {
        bestT = t;
        hit = true;
      }
    }
  }

  // Optional cylindrical obstacle inside tank for testing STATION_KEEP
  if (obstacleActive) {
    const ox = origin.x - OBSTACLE_SPEC.pos.x;
    const oy = origin.y - OBSTACLE_SPEC.pos.y;
    const a = dir.x * dir.x + dir.y * dir.y;
    if (a > 1e-6) {
      const b = 2 * (ox * dir.x + oy * dir.y);
      const c = ox * ox + oy * oy - OBSTACLE_SPEC.radius * OBSTACLE_SPEC.radius;
      const disc = b * b - 4 * a * c;
      if (disc >= 0) {
        const sqrtD = Math.sqrt(disc);
        for (const t of [(-b - sqrtD) / (2 * a), (-b + sqrtD) / (2 * a)]) {
          if (t > 0.05 && t < bestT) {
            const pz = origin.z + dir.z * t;
            if (
              pz >= OBSTACLE_SPEC.pos.z - OBSTACLE_SPEC.height * 0.5 &&
              pz <= OBSTACLE_SPEC.pos.z + OBSTACLE_SPEC.height * 0.5
            ) {
              bestT = t;
              hit = true;
            }
          }
        }
      }
    }
  }

  return {
    rangeM: bestT,
    hitPoint: hit
      ? {
          x: origin.x + dir.x * bestT,
          y: origin.y + dir.y * bestT,
          z: origin.z + dir.z * bestT,
        }
      : null,
  };
}

/**
 * Full TypeScript simulation replicating all 9 ROS 2 nodes in `src/drone/drone/`
 * and the Gazebo ODE tank test physics from `worlds/tank_test.sdf`.
 */
export class UndercurrentSimulation {
  simTimeS = 0;
  paused = false;

  // TetherLatch state
  tetherState: TetherState = 'ATTACHED';

  // Mission / FlightController state
  missionMode: MissionMode = 'TETHERED';
  thermalFault = false;
  safetyGateReason = 'OK';
  private lastCmdTimeS = 0;
  private timeoutLogged = false;

  // SensorsNode state
  private batteryFilteredPct = 100.0;
  private lastSensorTickS = -1;

  // ThermalMonitorNode state
  private thermalPeakC = 42.0;
  private lastThermalStatus = '';
  private lastThermalTickS = -1;
  private thermalLoadC = 0.0;
  private currentTempC = 42.0;

  // SonarNode state
  private lastSonarPingS = -1;
  private lastSonarFreshS = 0;
  private sonarRangeM = 6.0;
  private sonarValid = true;
  private sonarHitPoint: Vec3 | null = null;
  private sonarPingHz = 2.0;
  private sonarStatus = 'OK|STATE=ATTACHED|HZ=2.0';

  // CameraNode state
  private lastCamFrameS = -1;
  private lastCamFreshS = 0;
  private camFramesRx = 0;
  private camFps = 15.0;
  private lightLevel = 1.0;
  private camStatus = 'OK|STATE=ATTACHED';

  // BuoyLinkNode state
  private lastGpsTimeS = -1;
  private lastRelayOkS = 0;
  private txImg = 0;
  private txRng = 0;
  private lastTensionN = 0;
  private lastCableDistM = 1.25;
  private buoyStatus = 'STATE=ATTACHED|GPS=OK(BEACON)|RELAY=ACTIVE|TX_IMG=0|TX_RNG=0|TENSION_N=0.0';
  private gpsLat = 37.8716;
  private gpsLon = -122.2727;

  // Physical bodies (ROS Z-up frame)
  drone: BodyState = this.initialDrone();
  buoy: BodyState = this.initialBuoy();

  // Last wrench/thruster snapshots
  private autonomyWrench: Wrench = zeroWrench();
  private safeWrench: Wrench = zeroWrench();
  private lastThrusters: ThrusterOutputs = {
    fl: 0,
    fr: 0,
    rl: 0,
    rr: 0,
    vl: 0,
    vr: 0,
    limitN: DRONE_SPEC.tetheredMaxN,
    derated: false,
  };

  // Event log (ring buffer)
  private events: SimEvent[] = [];
  private nextEventId = 1;

  // Cached world attachment anchors
  private buoyOutletWorld: Vec3 = { x: -0.12, y: 0, z: -0.045 };
  private dronePortWorld: Vec3 = { x: -0.12, y: 0, z: -1.18 };

  constructor() {
    this.logEvent('tether_latch', 'info', 'Initialized in ATTACHED state (detachable_tether=true).');
    this.logEvent('sim', 'info', 'Loaded 12m × 8m × 4m tank_test basin with LIFELINE 6-thruster ROV.');
    this.updateAnchors();
  }

  private initialDrone(): BodyState {
    return {
      pos: { x: 0.0, y: 0.0, z: -1.25 },
      vel: { x: 0, y: 0, z: 0 },
      yaw: 0,
      pitch: 0,
      roll: 0,
      angVel: { x: 0, y: 0, z: 0 },
    };
  }

  private initialBuoy(): BodyState {
    return {
      pos: { x: -0.12, y: 0.0, z: 0.0 },
      vel: { x: 0, y: 0, z: 0 },
      yaw: 0,
      pitch: 0,
      roll: 0,
      angVel: { x: 0, y: 0, z: 0 },
    };
  }

  reset(): void {
    this.simTimeS = 0;
    this.paused = false;
    this.tetherState = 'ATTACHED';
    this.missionMode = 'TETHERED';
    this.thermalFault = false;
    this.safetyGateReason = 'OK';
    this.lastCmdTimeS = 0;
    this.timeoutLogged = false;
    this.batteryFilteredPct = 100.0;
    this.lastSensorTickS = -1;
    this.thermalPeakC = 42.0;
    this.lastThermalStatus = '';
    this.lastThermalTickS = -1;
    this.thermalLoadC = 0.0;
    this.currentTempC = 42.0;
    this.lastSonarPingS = -1;
    this.lastSonarFreshS = 0;
    this.lastCamFrameS = -1;
    this.lastCamFreshS = 0;
    this.camFramesRx = 0;
    this.txImg = 0;
    this.txRng = 0;
    this.lastTensionN = 0;
    this.drone = this.initialDrone();
    this.buoy = this.initialBuoy();
    this.autonomyWrench = zeroWrench();
    this.safeWrench = zeroWrench();
    this.events = [];
    this.logEvent('sim', 'info', 'Simulation reset to initial tank spawn poses.');
    this.updateAnchors();
  }

  private logEvent(node: string, level: 'info' | 'warn' | 'error', message: string): void {
    this.events.unshift({
      id: this.nextEventId++,
      timeS: this.simTimeS,
      node,
      level,
      message,
    });
    if (this.events.length > 24) {
      this.events.length = 24;
    }
  }

  /** Service: /tether/release (exact rules from tether_latch.py) */
  callTetherRelease(faults: FaultInjection): { success: boolean; message: string } {
    if (!faults.detachableTether) {
      const msg = 'Refused: detachable_tether is disabled.';
      this.logEvent('tether_latch', 'warn', msg);
      return { success: false, message: msg };
    }
    if (faults.leakDetected) {
      const msg = 'Refused: leak detected.';
      this.logEvent('tether_latch', 'error', msg);
      return { success: false, message: msg };
    }
    if (this.batteryFilteredPct < 35.0) {
      const msg = 'Refused: insufficient battery for untethered mission (<35%).';
      this.logEvent('tether_latch', 'warn', msg);
      return { success: false, message: msg };
    }
    if (this.tetherState !== 'ATTACHED') {
      const msg = `Refused: cannot release from ${this.tetherState}.`;
      this.logEvent('tether_latch', 'warn', msg);
      return { success: false, message: msg };
    }

    this.tetherState = 'DETACHED';
    this.lastRelayOkS = -999;
    this.lastTensionN = 0;
    const msg = 'Tether released; vehicle is DETACHED.';
    this.logEvent('tether_latch', 'info', msg);
    return { success: true, message: msg };
  }

  /** Service: /tether/arm_dock (exact rules from tether_latch.py) */
  callArmDock(): { success: boolean; message: string } {
    if (this.tetherState === 'DETACHED') {
      this.tetherState = 'DOCKING';
      const msg = 'Docking armed.';
      this.logEvent('tether_latch', 'info', msg);
      return { success: true, message: msg };
    }
    const msg = `Cannot arm dock from ${this.tetherState}.`;
    this.logEvent('tether_latch', 'warn', msg);
    return { success: false, message: msg };
  }

  /** Allow re-attaching once docking or via explicit dock latch action */
  callDockComplete(): { success: boolean; message: string } {
    if (this.tetherState === 'DOCKING' || this.tetherState === 'DETACHED') {
      this.tetherState = 'ATTACHED';
      this.logEvent('tether_latch', 'info', 'Plug latched to buoy outlet; state is ATTACHED.');
      return { success: true, message: 'Attached to buoy outlet.' };
    }
    return { success: false, message: 'Already attached.' };
  }

  clearThermalFault(): void {
    this.thermalFault = false;
    this.logEvent('flight_controller', 'info', 'Thermal fault latch cleared by operator.');
  }

  private updateAnchors(): void {
    const rBuoy = rotateByEuler(
      BUOY_SPEC.outletOffset,
      this.buoy.roll,
      this.buoy.pitch,
      this.buoy.yaw,
    );
    const rDrone = rotateByEuler(
      DRONE_SPEC.tetherPortOffset,
      this.drone.roll,
      this.drone.pitch,
      this.drone.yaw,
    );
    this.buoyOutletWorld = {
      x: this.buoy.pos.x + rBuoy.x,
      y: this.buoy.pos.y + rBuoy.y,
      z: this.buoy.pos.z + rBuoy.z,
    };
    this.dronePortWorld = {
      x: this.drone.pos.x + rDrone.x,
      y: this.drone.pos.y + rDrone.y,
      z: this.drone.pos.z + rDrone.z,
    };
    const dx = this.buoyOutletWorld.x - this.dronePortWorld.x;
    const dy = this.buoyOutletWorld.y - this.dronePortWorld.y;
    const dz = this.buoyOutletWorld.z - this.dronePortWorld.z;
    this.lastCableDistM = Math.sqrt(dx * dx + dy * dy + dz * dz);
  }

  step(dtRaw: number, faults: FaultInjection, pilot: ManualPilotInput): void {
    if (this.paused) return;
    const dt = clamp(dtRaw, 0.001, 0.05);
    this.simTimeS += dt;
    const t = this.simTimeS;

    // 1. SensorsNode (2 Hz)
    const sagAllowance = this.tetherState === 'DETACHED' ? 5.0 : 2.0;
    if (t - this.lastSensorTickS >= 0.5) {
      this.lastSensorTickS = t;
      const adjustedPct = clamp(faults.rawBatteryPct + sagAllowance, 0.0, 100.0);
      this.batteryFilteredPct = 0.8 * this.batteryFilteredPct + 0.2 * adjustedPct;
    }

    // 2. ThermalMonitorNode (2 Hz) + slight dynamic heating under thruster load
    const thrustMag =
      Math.abs(this.lastThrusters.fl) +
      Math.abs(this.lastThrusters.fr) +
      Math.abs(this.lastThrusters.rl) +
      Math.abs(this.lastThrusters.rr) +
      Math.abs(this.lastThrusters.vl) +
      Math.abs(this.lastThrusters.vr);
    const targetHeat = clamp(thrustMag * 0.14, 0, 22);
    this.thermalLoadC += (targetHeat - this.thermalLoadC) * Math.min(1, dt * 0.25);

    const cpuTemp = 42.0 + this.thermalLoadC + faults.tempOffsetC;
    const escTemp = 39.0 + this.thermalLoadC * 1.15 + faults.tempOffsetC * 0.9;
    const battTemp = 35.0 + this.thermalLoadC * 0.65 + faults.tempOffsetC * 0.5;
    const maxTemp = Math.max(cpuTemp, escTemp, battTemp);
    this.currentTempC = maxTemp;
    this.thermalPeakC = Math.max(this.thermalPeakC, maxTemp);

    if (t - this.lastThermalTickS >= 0.5) {
      this.lastThermalTickS = t;
      const warnLimit = this.tetherState === 'DETACHED' ? 58.0 : 65.0;
      let status: string;
      if (maxTemp >= 75.0) {
        status = `CRITICAL:${maxTemp.toFixed(1)}C`;
      } else if (maxTemp >= warnLimit) {
        status = `WARN:${maxTemp.toFixed(1)}C`;
      } else {
        status = `OK:${maxTemp.toFixed(1)}C`;
      }
      if (status !== this.lastThermalStatus) {
        this.lastThermalStatus = status;
        if (status.startsWith('CRITICAL')) {
          this.logEvent('thermal_monitor', 'error', `${status}|STATE=${this.tetherState}`);
        } else if (status.startsWith('WARN')) {
          this.logEvent('thermal_monitor', 'warn', `${status}|STATE=${this.tetherState}`);
        }
      }
      // FlightControllerBridge latches thermal_fault when temp >= 75°C
      if (maxTemp >= 75.0 && !this.thermalFault) {
        this.thermalFault = true;
        this.logEvent(
          'flight_controller',
          'error',
          `THERMAL LIMIT (${maxTemp.toFixed(1)} C): zeroing thruster wrench.`,
        );
      }
    }

    // 3. SonarNode (adaptive ping rate: 10 Hz DOCKING, 5 Hz DETACHED, 2 Hz ATTACHED)
    this.sonarPingHz =
      this.tetherState === 'DOCKING' ? 10.0 : this.tetherState === 'DETACHED' ? 5.0 : 2.0;
    const sonarPeriod = 1.0 / this.sonarPingHz;
    if (!faults.sonarStale && t - this.lastSonarPingS >= sonarPeriod) {
      this.lastSonarPingS = t;
      const originOffset = rotateByEuler(
        DRONE_SPEC.sonarOffset,
        this.drone.roll,
        this.drone.pitch,
        this.drone.yaw,
      );
      const sonarOrigin = {
        x: this.drone.pos.x + originOffset.x,
        y: this.drone.pos.y + originOffset.y,
        z: this.drone.pos.z + originOffset.z,
      };
      const sonarDir = rotateByEuler(
        { x: 1, y: 0, z: 0 },
        this.drone.roll,
        this.drone.pitch,
        this.drone.yaw,
      );
      const res = computeSonarRange(sonarOrigin, sonarDir, faults.obstacleActive);
      this.sonarRangeM = res.rangeM;
      this.sonarHitPoint = res.hitPoint;
      this.sonarValid = res.rangeM >= 0.3 && res.rangeM <= 30.0;
      this.lastSonarFreshS = t;
      this.sonarStatus = `${this.sonarValid ? 'OK' : 'INVALID'}|STATE=${this.tetherState}|HZ=${this.sonarPingHz.toFixed(1)}`;
      if (this.tetherState !== 'DETACHED') {
        this.txRng += 1;
      }
    }
    const sonarFresh = !faults.sonarStale && t - this.lastSonarFreshS <= 1.0;

    // 4. CameraNode (15 fps ATTACHED, 5 fps DETACHED; lights 1.0 vs 0.35)
    this.camFps = this.tetherState === 'DETACHED' ? 5.0 : 15.0;
    this.lightLevel = this.tetherState === 'DETACHED' ? 0.35 : 1.0;
    if (!faults.cameraStale && t - this.lastCamFrameS >= 1.0 / this.camFps) {
      this.lastCamFrameS = t;
      this.lastCamFreshS = t;
      this.camFramesRx += 1;
      if (this.tetherState !== 'DETACHED') {
        this.txImg += 1;
        this.lastRelayOkS = t;
      }
    }
    const camAge = t - this.lastCamFreshS;
    const cameraFresh = !faults.cameraStale && camAge <= 1.0;
    this.camStatus = cameraFresh
      ? `OK|STATE=${this.tetherState}`
      : `STALE:${camAge.toFixed(2)}s|STATE=${this.tetherState}`;

    // 5. BuoyLinkNode GPS status (1 Hz)
    if (faults.buoyGpsFix && t - this.lastGpsTimeS >= 1.0) {
      this.lastGpsTimeS = t;
    }

    // 6. AutonomyNode FSM (exact logic from autonomy_node.py, scaled gently for tank feel)
    const obstacleClose = sonarFresh && this.sonarRangeM < 1.5;
    let nextMode: MissionMode = 'TETHERED';
    const aw = zeroWrench();

    if (faults.leakDetected) {
      nextMode = 'ABORT';
    } else if (this.tetherState === 'DETACHED') {
      if (this.batteryFilteredPct <= 30.0 || maxTemp >= 60.0) {
        nextMode = 'RETURN_DOCK';
        if (!obstacleClose) {
          aw.force.x = -1.5;
        }
      } else if (obstacleClose || !sonarFresh) {
        nextMode = 'STATION_KEEP';
      } else {
        nextMode = 'UNTETHERED';
        aw.force.x = cameraFresh ? 1.0 : 0.0;
      }
    } else if (this.tetherState === 'DOCKING') {
      nextMode = 'DOCKING';
      if (sonarFresh && this.sonarRangeM >= 1.5) {
        aw.force.x = -0.5;
      }
    } else {
      nextMode = 'TETHERED';
    }

    if (nextMode !== this.missionMode) {
      this.logEvent('autonomy_node', nextMode === 'ABORT' ? 'error' : 'info', `Mode → ${nextMode}`);
      this.missionMode = nextMode;
    }

    // Combine manual pilot wrench when enabled (allows steering in tank for testing)
    if (pilot.enabled && nextMode !== 'ABORT') {
      aw.force.x += pilot.surge * 18.0;
      aw.force.y += pilot.sway * 14.0;
      aw.force.z += pilot.heave * 12.0;
      aw.torque.z += pilot.yaw * 4.5;
    }
    this.autonomyWrench = aw;
    this.lastCmdTimeS = t;

    // 7. FlightControllerBridge safety gate (exact rules from flight_controller.py)
    const isUntethered =
      this.tetherState === 'DETACHED' || this.missionMode === 'UNTETHERED';
    const timeoutSec = isUntethered ? 0.25 : 0.5;
    const staleCmd = t - this.lastCmdTimeS > timeoutSec;
    const lowBattery = this.batteryFilteredPct <= 15.0;
    const modeAllowed = this.missionMode !== 'ABORT';

    if (faults.leakDetected) {
      this.safeWrench = zeroWrench();
      this.safetyGateReason = 'KILL: LEAK DETECTED';
    } else if (this.thermalFault) {
      this.safeWrench = zeroWrench();
      this.safetyGateReason = 'KILL: THERMAL LIMIT (>=75°C)';
    } else if (lowBattery) {
      this.safeWrench = zeroWrench();
      this.safetyGateReason = 'KILL: LOW BATTERY (<=15%)';
    } else if (!modeAllowed) {
      this.safeWrench = zeroWrench();
      this.safetyGateReason = `KILL: MODE ${this.missionMode}`;
    } else if (staleCmd) {
      this.safeWrench = zeroWrench();
      this.safetyGateReason = `KILL: CMD TIMEOUT (${timeoutSec}s)`;
      if (!this.timeoutLogged) {
        this.timeoutLogged = true;
        this.logEvent('flight_controller', 'warn', `Command timeout > ${timeoutSec.toFixed(2)}s`);
      }
    } else {
      this.timeoutLogged = false;
      this.safeWrench = {
        force: { ...aw.force },
        torque: { ...aw.torque },
      };
      this.safetyGateReason = 'ACTIVE';
    }

    // 8. Thrusters 6-DOF allocator (exact math from thrusters.py)
    const baseLimit =
      this.tetherState === 'ATTACHED' ? DRONE_SPEC.tetheredMaxN : DRONE_SPEC.untetheredMaxN;
    const derated = maxTemp >= 65.0;
    const limitN = derated ? baseLimit * 0.6 : baseLimit;
    const rArm = DRONE_SPEC.halfWidthM;
    const { x: fx, y: fy, z: fz } = this.safeWrench.force;
    const { x: tx, z: tz } = this.safeWrench.torque;

    const yawTerm = (tz / Math.max(rArm, 1e-3)) * 0.25;
    const fl = clamp(0.25 * fx - 0.25 * fy + yawTerm, -limitN, limitN);
    const fr = clamp(0.25 * fx + 0.25 * fy - yawTerm, -limitN, limitN);
    const rl = clamp(0.25 * fx + 0.25 * fy + yawTerm, -limitN, limitN);
    const rr = clamp(0.25 * fx - 0.25 * fy - yawTerm, -limitN, limitN);

    const rollTerm = (tx / Math.max(rArm, 1e-3)) * 0.5;
    const vl = clamp(0.5 * fz + rollTerm, -limitN, limitN);
    const vr = clamp(0.5 * fz - rollTerm, -limitN, limitN);

    this.lastThrusters = { fl, fr, rl, rr, vl, vr, limitN, derated };

    // Reconstruct effective body-frame wrench from clamped thrusters
    const effFx = fl + fr + rl + rr;
    const effFy = -fl + fr + rl - rr;
    const effFz = vl + vr;
    const effTz = (fl - fr + rl - rr) * rArm;

    const worldForce = rotateByEuler(
      { x: effFx, y: effFy, z: effFz },
      this.drone.roll,
      this.drone.pitch,
      this.drone.yaw,
    );

    // 9. BuoyLinkNode spring-damper tether physics (exact formula from buoy_link_node.py)
    this.updateAnchors();
    let fDroneTether: Vec3 = { x: 0, y: 0, z: 0 };
    let fBuoyTether: Vec3 = { x: 0, y: 0, z: 0 };
    let tDroneTether: Vec3 = { x: 0, y: 0, z: 0 };

    if (this.tetherState === 'ATTACHED') {
      const dx = this.buoyOutletWorld.x - this.dronePortWorld.x;
      const dy = this.buoyOutletWorld.y - this.dronePortWorld.y;
      const dz = this.buoyOutletWorld.z - this.dronePortWorld.z;
      const dist = Math.sqrt(dx * dx + dy * dy + dz * dz);
      this.lastCableDistM = dist;

      if (dist > 1e-6) {
        const ux = dx / dist;
        const uy = dy / dist;
        const uz = dz / dist;
        const stretch = dist - TETHER_SPEC.restLengthM;

        if (stretch > 0) {
          const relVAlong =
            (this.buoy.vel.x - this.drone.vel.x) * ux +
            (this.buoy.vel.y - this.drone.vel.y) * uy +
            (this.buoy.vel.z - this.drone.vel.z) * uz;
          const tension = clamp(
            TETHER_SPEC.springK * stretch + TETHER_SPEC.dampingC * relVAlong,
            0.0,
            TETHER_SPEC.maxTensionN,
          );
          this.lastTensionN = tension;
          fDroneTether = { x: tension * ux, y: tension * uy, z: tension * uz };
          fBuoyTether = { x: -fDroneTether.x, y: -fDroneTether.y, z: -fDroneTether.z };

          const rDrone = rotateByEuler(
            DRONE_SPEC.tetherPortOffset,
            this.drone.roll,
            this.drone.pitch,
            this.drone.yaw,
          );
          tDroneTether = cross(rDrone, fDroneTether);
        } else {
          this.lastTensionN = 0;
        }
      }
    } else {
      this.lastTensionN = 0;
    }

    // Auto-dock detection if vehicle enters docking cone beneath buoy
    if (this.tetherState === 'DOCKING' && this.lastCableDistM < 0.72) {
      this.tetherState = 'ATTACHED';
      this.logEvent('tether_latch', 'info', 'Auto-docked at buoy outlet! State → ATTACHED.');
    }

    // 10. Integrate Drone kinematics with hydrodynamic drag & neutral buoyancy
    const linDragDrone = 18.0;
    const angDragDrone = 3.2;
    const droneAx = (worldForce.x + fDroneTether.x - linDragDrone * this.drone.vel.x) / DRONE_SPEC.massKg;
    const droneAy = (worldForce.y + fDroneTether.y - linDragDrone * this.drone.vel.y) / DRONE_SPEC.massKg;
    // Slight negative buoyancy trimmed gently near current depth so ROV hovers naturally
    const droneAz = (worldForce.z + fDroneTether.z - linDragDrone * this.drone.vel.z) / DRONE_SPEC.massKg;

    this.drone.vel.x += droneAx * dt;
    this.drone.vel.y += droneAy * dt;
    this.drone.vel.z += droneAz * dt;

    this.drone.pos.x += this.drone.vel.x * dt;
    this.drone.pos.y += this.drone.vel.y * dt;
    this.drone.pos.z += this.drone.vel.z * dt;

    // Tank basin collision walls (12m x 8m x 4m)
    const maxDX = TANK_SPEC.lengthX * 0.5 - DRONE_SPEC.length * 0.5 - 0.12;
    const maxDY = TANK_SPEC.widthY * 0.5 - DRONE_SPEC.width * 0.5 - 0.12;
    const minDZ = TANK_SPEC.floorZ + DRONE_SPEC.height * 0.5 + 0.12;
    const maxDZ = TANK_SPEC.surfaceZ - DRONE_SPEC.height * 0.5 - 0.08;

    if (this.drone.pos.x > maxDX) {
      this.drone.pos.x = maxDX;
      this.drone.vel.x = Math.min(0, this.drone.vel.x);
    }
    if (this.drone.pos.x < -maxDX) {
      this.drone.pos.x = -maxDX;
      this.drone.vel.x = Math.max(0, this.drone.vel.x);
    }
    if (this.drone.pos.y > maxDY) {
      this.drone.pos.y = maxDY;
      this.drone.vel.y = Math.min(0, this.drone.vel.y);
    }
    if (this.drone.pos.y < -maxDY) {
      this.drone.pos.y = -maxDY;
      this.drone.vel.y = Math.max(0, this.drone.vel.y);
    }
    if (this.drone.pos.z < minDZ) {
      this.drone.pos.z = minDZ;
      this.drone.vel.z = Math.max(0, this.drone.vel.z);
    }
    if (this.drone.pos.z > maxDZ) {
      this.drone.pos.z = maxDZ;
      this.drone.vel.z = Math.min(0, this.drone.vel.z);
    }

    // Optional obstacle collision
    if (faults.obstacleActive) {
      const ox = this.drone.pos.x - OBSTACLE_SPEC.pos.x;
      const oy = this.drone.pos.y - OBSTACLE_SPEC.pos.y;
      const minDist = OBSTACLE_SPEC.radius + 0.36;
      const d = Math.hypot(ox, oy);
      if (d < minDist && d > 1e-4 && this.drone.pos.z > OBSTACLE_SPEC.pos.z - 1.35 && this.drone.pos.z < OBSTACLE_SPEC.pos.z + 1.35) {
        const nx = ox / d;
        const ny = oy / d;
        this.drone.pos.x = OBSTACLE_SPEC.pos.x + nx * minDist;
        this.drone.pos.y = OBSTACLE_SPEC.pos.y + ny * minDist;
        const vn = this.drone.vel.x * nx + this.drone.vel.y * ny;
        if (vn < 0) {
          this.drone.vel.x -= vn * nx;
          this.drone.vel.y -= vn * ny;
        }
      }
    }

    // Drone rotational dynamics (yaw torque + self-righting pitch/roll restoring moment)
    const yawAcc = (effTz - angDragDrone * this.drone.angVel.z) / DRONE_SPEC.izz;
    const rollAcc = (tDroneTether.x - 10.0 * this.drone.roll - 2.6 * this.drone.angVel.x) / DRONE_SPEC.ixx;
    const pitchAcc = (tDroneTether.y - 10.0 * this.drone.pitch - 2.6 * this.drone.angVel.y) / DRONE_SPEC.iyy;

    this.drone.angVel.z += yawAcc * dt;
    this.drone.angVel.x += rollAcc * dt;
    this.drone.angVel.y += pitchAcc * dt;
    this.drone.yaw += this.drone.angVel.z * dt;
    this.drone.roll = clamp(this.drone.roll + this.drone.angVel.x * dt, -0.35, 0.35);
    this.drone.pitch = clamp(this.drone.pitch + this.drone.angVel.y * dt, -0.35, 0.35);

    // 11. Integrate surface buoy with waterplane buoyancy spring & gentle wave bobbing
    const waveZ = Math.sin(t * 1.45) * 0.018 + Math.cos(t * 0.9 + this.buoy.pos.x * 0.6) * 0.011;
    const buoyDrag = 14.0;
    const buoyHydroK = 140.0;
    const buoyHydroC = 22.0;

    const buoyAx = (fBuoyTether.x - buoyDrag * this.buoy.vel.x) / BUOY_SPEC.massKg;
    const buoyAy = (fBuoyTether.y - buoyDrag * this.buoy.vel.y) / BUOY_SPEC.massKg;
    const buoyAz =
      (fBuoyTether.z +
        buoyHydroK * (waveZ - this.buoy.pos.z) -
        buoyHydroC * this.buoy.vel.z) /
      BUOY_SPEC.massKg;

    this.buoy.vel.x += buoyAx * dt;
    this.buoy.vel.y += buoyAy * dt;
    this.buoy.vel.z += buoyAz * dt;
    this.buoy.pos.x += this.buoy.vel.x * dt;
    this.buoy.pos.y += this.buoy.vel.y * dt;
    this.buoy.pos.z = clamp(this.buoy.pos.z + this.buoy.vel.z * dt, -0.45, 0.25);

    // Keep buoy inside tank walls
    const maxBX = TANK_SPEC.lengthX * 0.5 - BUOY_SPEC.radius - 0.15;
    const maxBY = TANK_SPEC.widthY * 0.5 - BUOY_SPEC.radius - 0.15;
    this.buoy.pos.x = clamp(this.buoy.pos.x, -maxBX, maxBX);
    this.buoy.pos.y = clamp(this.buoy.pos.y, -maxBY, maxBY);
    this.buoy.roll = Math.sin(t * 1.2) * 0.045 - clamp(this.buoy.vel.y * 0.12, -0.18, 0.18);
    this.buoy.pitch = Math.cos(t * 1.05) * 0.04 + clamp(this.buoy.vel.x * 0.12, -0.18, 0.18);

    this.updateAnchors();

    // Physical inextensible tether constraint while ATTACHED:
    // keep the buoy following across the surface and prevent over-stretching the cable.
    if (this.tetherState === 'ATTACHED') {
      const maxCableLen = TETHER_SPEC.restLengthM + 0.12;
      const dx = this.buoyOutletWorld.x - this.dronePortWorld.x;
      const dy = this.buoyOutletWorld.y - this.dronePortWorld.y;
      const dz = this.buoyOutletWorld.z - this.dronePortWorld.z;
      const dist = Math.sqrt(dx * dx + dy * dy + dz * dz);
      if (dist > maxCableLen && dist > 1e-6) {
        const excess = dist - maxCableLen;
        const ux = dx / dist;
        const uy = dy / dist;
        const uz = dz / dist;

        // Share horizontal correction (buoy glides easily), hold buoy near surface vertically
        this.buoy.pos.x = clamp(this.buoy.pos.x - ux * excess * 0.7, -maxBX, maxBX);
        this.buoy.pos.y = clamp(this.buoy.pos.y - uy * excess * 0.7, -maxBY, maxBY);
        this.drone.pos.x = clamp(this.drone.pos.x + ux * excess * 0.3, -maxDX, maxDX);
        this.drone.pos.y = clamp(this.drone.pos.y + uy * excess * 0.3, -maxDY, maxDY);
        this.drone.pos.z = clamp(this.drone.pos.z + uz * excess, minDZ, maxDZ);

        // Remove outward relative velocity along the taut tether
        const relOut =
          (this.buoy.vel.x - this.drone.vel.x) * ux +
          (this.buoy.vel.y - this.drone.vel.y) * uy +
          (this.buoy.vel.z - this.drone.vel.z) * uz;
        if (relOut > 0) {
          this.drone.vel.x += ux * relOut * 0.65;
          this.drone.vel.y += uy * relOut * 0.65;
          this.drone.vel.z += uz * relOut;
          this.buoy.vel.x -= ux * relOut * 0.35;
          this.buoy.vel.y -= uy * relOut * 0.35;
        }
        this.updateAnchors();
      }
    }

    // Update Buoy status string
    const relayFresh = this.tetherState !== 'DETACHED' && t - this.lastRelayOkS <= 1.0;
    const gpsOk = faults.buoyGpsFix && t - this.lastGpsTimeS <= 2.0;
    const gpsMode = this.tetherState === 'DETACHED' ? 'EST_DRONE_LOC' : 'BEACON';
    const relayLabel =
      this.tetherState === 'DETACHED'
        ? 'OFF(DETACHED)'
        : relayFresh
          ? 'ACTIVE'
          : 'IDLE_OR_STALE';
    this.buoyStatus = `STATE=${this.tetherState}|GPS=${gpsOk ? 'OK' : 'STALE'}(${gpsMode})|RELAY=${relayLabel}|TX_IMG=${this.txImg}|TX_RNG=${this.txRng}|TENSION_N=${this.lastTensionN.toFixed(1)}`;
  }

  getSnapshot(faults: FaultInjection): SimSnapshot {
    const relayFresh =
      this.tetherState !== 'DETACHED' && this.simTimeS - this.lastRelayOkS <= 1.0;
    const gpsOk = faults.buoyGpsFix && this.simTimeS - this.lastGpsTimeS <= 2.0;
    const covM2 = this.tetherState === 'DETACHED' ? 400.0 : 4.0;

    return {
      simTimeS: this.simTimeS,
      paused: this.paused,
      tetherState: this.tetherState,
      missionMode: this.missionMode,
      drone: {
        ...this.drone,
        pos: { ...this.drone.pos },
        vel: { ...this.drone.vel },
        angVel: { ...this.drone.angVel },
      },
      buoy: {
        ...this.buoy,
        pos: { ...this.buoy.pos },
        vel: { ...this.buoy.vel },
        angVel: { ...this.buoy.angVel },
      },
      buoyOutletWorld: { ...this.buoyOutletWorld },
      dronePortWorld: { ...this.dronePortWorld },
      depthM: Math.max(0, -this.drone.pos.z),
      batteryFilteredPct: this.batteryFilteredPct,
      batterySagAllowancePct: this.tetherState === 'DETACHED' ? 5.0 : 2.0,
      thermalFault: this.thermalFault,
      safetyGateReason: this.safetyGateReason,
      autonomyWrench: this.autonomyWrench,
      safeWrench: this.safeWrench,
      thrusters: { ...this.lastThrusters },
      thermal: {
        cpu: 42.0 + this.thermalLoadC + faults.tempOffsetC,
        esc: 39.0 + this.thermalLoadC * 1.15 + faults.tempOffsetC * 0.9,
        battery: 35.0 + this.thermalLoadC * 0.65 + faults.tempOffsetC * 0.5,
        max: this.currentTempC,
        peak: this.thermalPeakC,
        status: this.lastThermalStatus || 'OK:42.0C',
      },
      sonar: {
        rangeM: this.sonarRangeM,
        valid: this.sonarValid,
        pingHz: this.sonarPingHz,
        fovRad: 0.45,
        minRangeM: 0.3,
        maxRangeM: 30.0,
        status: this.sonarStatus,
        hitPointRos: this.sonarHitPoint ? { ...this.sonarHitPoint } : null,
      },
      camera: {
        fps: this.camFps,
        lightLevel: this.lightLevel,
        framesRx: this.camFramesRx,
        status: this.camStatus,
      },
      buoyLink: {
        gpsStatus: gpsOk ? 'FIX' : 'NO_FIX',
        gpsMode: this.tetherState === 'DETACHED' ? 'EST_DRONE_LOC' : 'BEACON',
        covarianceM2: covM2,
        lat: this.gpsLat + this.buoy.pos.y * 0.000009,
        lon: this.gpsLon + this.buoy.pos.x * 0.000011,
        relayActive: this.tetherState !== 'DETACHED' && relayFresh,
        relayLabel:
          this.tetherState === 'DETACHED'
            ? 'OFF(DETACHED)'
            : relayFresh
              ? 'ACTIVE'
              : 'IDLE_OR_STALE',
        txImg: this.txImg,
        txRng: this.txRng,
        tensionN: this.lastTensionN,
        cableDistM: this.lastCableDistM,
        restLengthM: TETHER_SPEC.restLengthM,
        statusString: this.buoyStatus,
      },
      events: this.events.slice(0, 10),
    };
  }
}
