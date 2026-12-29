import { useCallback, useEffect, useRef, useState } from 'react';
import { ControlDock } from './components/ControlDock';
import { TankViewport } from './components/TankViewport';
import { UndercurrentSimulation } from './sim/physics';
import { CameraPreset, FaultInjection, ManualPilotInput, SimSnapshot } from './sim/types';

const INITIAL_FAULTS: FaultInjection = {
  leakDetected: false,
  rawBatteryPct: 92,
  tempOffsetC: 0,
  sonarStale: false,
  cameraStale: false,
  detachableTether: true,
  buoyGpsFix: true,
  obstacleActive: true,
};

export function App() {
  const simRef = useRef<UndercurrentSimulation>(new UndercurrentSimulation());
  const faultsRef = useRef<FaultInjection>({ ...INITIAL_FAULTS });
  const pilotRef = useRef<ManualPilotInput>({
    surge: 0,
    sway: 0,
    heave: 0,
    yaw: 0,
    enabled: true,
  });

  const [snap, setSnap] = useState<SimSnapshot>(() =>
    simRef.current.getSnapshot(faultsRef.current),
  );
  const [faults, setFaults] = useState<FaultInjection>(INITIAL_FAULTS);
  const [pilotEnabled, setPilotEnabled] = useState(true);
  const [cameraPreset, setCameraPreset] = useState<CameraPreset>('orbit');
  const [lastServiceMsg, setLastServiceMsg] = useState<string | null>(null);

  const flashMsg = useCallback((msg: string) => {
    setLastServiceMsg(msg);
  }, []);

  const handleUpdateFaults = useCallback((patch: Partial<FaultInjection>) => {
    setFaults((prev) => {
      const next = { ...prev, ...patch };
      faultsRef.current = next;
      return next;
    });
  }, []);

  const handleTogglePilot = useCallback((enabled: boolean) => {
    setPilotEnabled(enabled);
    pilotRef.current.enabled = enabled;
    if (!enabled) {
      pilotRef.current.surge = 0;
      pilotRef.current.sway = 0;
      pilotRef.current.heave = 0;
      pilotRef.current.yaw = 0;
    }
  }, []);

  const handlePilotButton = useCallback(
    (axis: keyof Omit<ManualPilotInput, 'enabled'>, val: number) => {
      if (!pilotRef.current.enabled && val !== 0) {
        setPilotEnabled(true);
        pilotRef.current.enabled = true;
      }
      pilotRef.current[axis] = val;
    },
    [],
  );

  // Keyboard pilot controls: WASD surge/sway, Q/E depth, Z/C yaw, Space pause/resume
  useEffect(() => {
    const keys = new Set<string>();
    const syncKeys = () => {
      if (!pilotRef.current.enabled) return;
      pilotRef.current.surge = (keys.has('w') || keys.has('arrowup') ? 1 : 0) - (keys.has('s') || keys.has('arrowdown') ? 1 : 0);
      pilotRef.current.sway = (keys.has('a') || keys.has('arrowleft') ? 1 : 0) - (keys.has('d') || keys.has('arrowright') ? 1 : 0);
      pilotRef.current.heave = (keys.has('e') ? 1 : 0) - (keys.has('q') ? 1 : 0);
      pilotRef.current.yaw = (keys.has('z') ? 1 : 0) - (keys.has('c') ? 1 : 0);
    };

    const onKeyDown = (e: KeyboardEvent) => {
      const tag = (e.target as HTMLElement | null)?.tagName;
      if (tag === 'INPUT' || tag === 'TEXTAREA') return;
      const k = e.key.toLowerCase();
      if (k === ' ') {
        e.preventDefault();
        simRef.current.paused = !simRef.current.paused;
        setSnap(simRef.current.getSnapshot(faultsRef.current));
        return;
      }
      keys.add(k);
      syncKeys();
    };
    const onKeyUp = (e: KeyboardEvent) => {
      keys.delete(e.key.toLowerCase());
      syncKeys();
    };
    const onBlur = () => {
      keys.clear();
      syncKeys();
    };

    window.addEventListener('keydown', onKeyDown);
    window.addEventListener('keyup', onKeyUp);
    window.addEventListener('blur', onBlur);
    return () => {
      window.removeEventListener('keydown', onKeyDown);
      window.removeEventListener('keyup', onKeyUp);
      window.removeEventListener('blur', onBlur);
    };
  }, []);

  const handleReleaseTether = useCallback(() => {
    const res = simRef.current.callTetherRelease(faultsRef.current);
    flashMsg(res.message);
    setSnap(simRef.current.getSnapshot(faultsRef.current));
  }, [flashMsg]);

  const handleArmDock = useCallback(() => {
    const res = simRef.current.callArmDock();
    flashMsg(res.message);
    setSnap(simRef.current.getSnapshot(faultsRef.current));
  }, [flashMsg]);

  const handleDockComplete = useCallback(() => {
    const res = simRef.current.callDockComplete();
    flashMsg(res.message);
    setSnap(simRef.current.getSnapshot(faultsRef.current));
  }, [flashMsg]);

  const handleTogglePause = useCallback(() => {
    simRef.current.paused = !simRef.current.paused;
    setSnap(simRef.current.getSnapshot(faultsRef.current));
  }, []);

  const handleReset = useCallback(() => {
    simRef.current.reset();
    faultsRef.current = { ...INITIAL_FAULTS };
    setFaults(INITIAL_FAULTS);
    pilotRef.current.surge = 0;
    pilotRef.current.sway = 0;
    pilotRef.current.heave = 0;
    pilotRef.current.yaw = 0;
    setCameraPreset('orbit');
    flashMsg('Simulation reset.');
    setSnap(simRef.current.getSnapshot(faultsRef.current));
  }, [flashMsg]);

  const handleClearThermalFault = useCallback(() => {
    simRef.current.clearThermalFault();
    flashMsg('Thermal fault latch cleared.');
    setSnap(simRef.current.getSnapshot(faultsRef.current));
  }, [flashMsg]);

  const handleManualOrbitStart = useCallback(() => {
    setCameraPreset('orbit');
  }, []);

  return (
    <div className="relative w-full h-full overflow-hidden bg-[#04111c]">
      {/* Full-viewport 3D tank test scene */}
      <TankViewport
        simRef={simRef}
        faultsRef={faultsRef}
        pilotRef={pilotRef}
        cameraPreset={cameraPreset}
        onSnapshot={setSnap}
        onManualOrbitStart={handleManualOrbitStart}
      />

      {/* Minimal top-left title & compact telemetry header (no mid-side occlusion) */}
      <div className="pointer-events-none fixed left-4 top-4 z-10 flex flex-col gap-1.5">
        <div className="flex items-baseline gap-2.5 rounded-lg border border-sky-400/20 bg-[#051522]/90 px-3.5 py-2 shadow-lg">
          <h1 className="text-sm font-semibold tracking-wide text-slate-100">
            UNDERCURRENT
          </h1>
          <span className="text-[11px] font-mono text-sky-300/90">
            LIFELINE ROV · 12×8×4m TANK
          </span>
        </div>

        <div className="flex flex-wrap items-center gap-2 rounded-lg border border-sky-400/15 bg-[#051522]/85 px-3 py-1.5 font-mono text-[11px] text-slate-300">
          <span>
            <span className="text-slate-500">DEPTH </span>
            {snap.depthM.toFixed(2)}m
          </span>
          <span className="text-slate-600">|</span>
          <span>
            <span className="text-slate-500">SONAR </span>
            {faults.sonarStale ? 'STALE' : `${snap.sonar.rangeM.toFixed(2)}m`}
          </span>
          <span className="text-slate-600">|</span>
          <span>
            <span className="text-slate-500">BATT </span>
            <span className={snap.batteryFilteredPct <= 30 ? 'text-orange-300' : 'text-emerald-300'}>
              {snap.batteryFilteredPct.toFixed(0)}%
            </span>
          </span>
          <span className="text-slate-600">|</span>
          <span>
            <span className="text-slate-500">TEMP </span>
            <span className={snap.thermal.max >= 65 ? 'text-red-300' : 'text-slate-200'}>
              {snap.thermal.max.toFixed(1)}°C
            </span>
          </span>
          <span className="text-slate-600">|</span>
          <span
            className={
              snap.safetyGateReason === 'ACTIVE' ? 'text-sky-300' : 'text-red-400 font-semibold'
            }
          >
            {snap.missionMode}
          </span>
        </div>
      </div>

      {/* Collapsible unified bottom control dock */}
      <ControlDock
        snap={snap}
        faults={faults}
        pilotEnabled={pilotEnabled}
        cameraPreset={cameraPreset}
        onReleaseTether={handleReleaseTether}
        onArmDock={handleArmDock}
        onDockComplete={handleDockComplete}
        onTogglePause={handleTogglePause}
        onReset={handleReset}
        onSetCameraPreset={setCameraPreset}
        onUpdateFaults={handleUpdateFaults}
        onClearThermalFault={handleClearThermalFault}
        onTogglePilot={handleTogglePilot}
        onPilotButton={handlePilotButton}
        lastServiceMsg={lastServiceMsg}
      />
    </div>
  );
}

export default App;
