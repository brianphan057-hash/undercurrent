import { useState } from 'react';
import {
  Anchor,
  ChevronDown,
  ChevronUp,
  Gauge,
  Pause,
  Play,
  Radio,
  RotateCcw,
  ShieldAlert,
  Unlink,
} from 'lucide-react';
import { CameraPreset, FaultInjection, ManualPilotInput, SimSnapshot } from '../sim/types';

type DockTab = 'tether' | 'pilot' | 'faults' | 'topics';

interface ControlDockProps {
  snap: SimSnapshot;
  faults: FaultInjection;
  pilotEnabled: boolean;
  cameraPreset: CameraPreset;
  onReleaseTether: () => void;
  onArmDock: () => void;
  onDockComplete: () => void;
  onTogglePause: () => void;
  onReset: () => void;
  onSetCameraPreset: (preset: CameraPreset) => void;
  onUpdateFaults: (patch: Partial<FaultInjection>) => void;
  onClearThermalFault: () => void;
  onTogglePilot: (enabled: boolean) => void;
  onPilotButton: (axis: keyof Omit<ManualPilotInput, 'enabled'>, val: number) => void;
  lastServiceMsg: string | null;
}

export function ControlDock({
  snap,
  faults,
  pilotEnabled,
  cameraPreset,
  onReleaseTether,
  onArmDock,
  onDockComplete,
  onTogglePause,
  onReset,
  onSetCameraPreset,
  onUpdateFaults,
  onClearThermalFault,
  onTogglePilot,
  onPilotButton,
  lastServiceMsg,
}: ControlDockProps) {
  const [collapsed, setCollapsed] = useState(false);
  const [tab, setTab] = useState<DockTab>('tether');

  const thrusterList = [
    { label: 'FL', val: snap.thrusters.fl },
    { label: 'FR', val: snap.thrusters.fr },
    { label: 'RL', val: snap.thrusters.rl },
    { label: 'RR', val: snap.thrusters.rr },
    { label: 'VL', val: snap.thrusters.vl },
    { label: 'VR', val: snap.thrusters.vr },
  ];

  const stateColor =
    snap.missionMode === 'ABORT'
      ? 'text-red-400 border-red-500/40 bg-red-950/60'
      : snap.tetherState === 'ATTACHED'
        ? 'text-amber-300 border-amber-400/35 bg-amber-950/50'
        : snap.tetherState === 'DOCKING'
          ? 'text-sky-300 border-sky-400/35 bg-sky-950/50'
          : 'text-orange-300 border-orange-400/35 bg-orange-950/50';

  return (
    <div
      className="fixed left-1/2 bottom-4 z-20 -translate-x-1/2 flex flex-col items-center"
      style={{ width: 'min(920px, 94vw)' }}
    >
      {/* Collapse/Expand toggle tab attached to top edge */}
      <button
        type="button"
        onClick={() => setCollapsed((c) => !c)}
        className="flex items-center gap-1.5 rounded-t-lg border border-b-0 border-sky-400/25 bg-[#061826]/95 px-3 py-1 text-[11px] font-medium tracking-wide text-slate-300 hover:text-white transition-colors cursor-pointer"
      >
        {collapsed ? <ChevronUp className="w-3.5 h-3.5" /> : <ChevronDown className="w-3.5 h-3.5" />}
        <span>{collapsed ? 'Show Controls' : 'Hide Controls'}</span>
      </button>

      {!collapsed && (
        <div className="w-full rounded-xl border border-sky-400/25 bg-[#051522]/95 shadow-2xl overflow-hidden">
          {/* Top bar: tabs + sim playback + service feedback */}
          <div className="flex flex-wrap items-center justify-between gap-2 border-b border-sky-400/15 px-3 py-2">
            <div className="flex items-center gap-1">
              {(
                [
                  { id: 'tether', label: 'Tether & View', icon: Anchor },
                  { id: 'pilot', label: 'Pilot & Thrusters', icon: Gauge },
                  { id: 'faults', label: 'Fault Injection', icon: ShieldAlert },
                  { id: 'topics', label: 'ROS Topics', icon: Radio },
                ] as const
              ).map(({ id, label, icon: Icon }) => (
                <button
                  key={id}
                  type="button"
                  onClick={() => setTab(id)}
                  className={`flex items-center gap-1.5 rounded-md px-2.5 py-1 text-xs font-medium transition-colors cursor-pointer ${
                    tab === id
                      ? 'bg-sky-500/25 text-sky-200 border border-sky-400/40'
                      : 'text-slate-400 hover:text-slate-200 border border-transparent'
                  }`}
                >
                  <Icon className="w-3.5 h-3.5" />
                  <span>{label}</span>
                </button>
              ))}
            </div>

            <div className="flex items-center gap-1.5">
              {lastServiceMsg && (
                <span className="hidden sm:inline max-w-[240px] truncate rounded bg-slate-900/90 px-2 py-0.5 text-[11px] font-mono text-sky-200 border border-sky-500/25">
                  {lastServiceMsg}
                </span>
              )}
              <button
                type="button"
                onClick={onTogglePause}
                title={snap.paused ? 'Resume' : 'Pause'}
                className="flex items-center gap-1 rounded-md border border-slate-600/50 bg-slate-800/80 px-2 py-1 text-xs text-slate-200 hover:bg-slate-700/80 cursor-pointer"
              >
                {snap.paused ? <Play className="w-3.5 h-3.5" /> : <Pause className="w-3.5 h-3.5" />}
                <span>{snap.paused ? 'Play' : 'Pause'}</span>
              </button>
              <button
                type="button"
                onClick={onReset}
                title="Reset Tank Simulation"
                className="flex items-center gap-1 rounded-md border border-slate-600/50 bg-slate-800/80 px-2 py-1 text-xs text-slate-200 hover:bg-slate-700/80 cursor-pointer"
              >
                <RotateCcw className="w-3.5 h-3.5" />
                <span>Reset</span>
              </button>
            </div>
          </div>

          {/* Tab content body */}
          <div className="px-4 py-3 text-xs">
            {tab === 'tether' && (
              <div className="flex flex-wrap items-center justify-between gap-4">
                <div className="flex flex-wrap items-center gap-2">
                  <span
                    className={`rounded border px-2 py-1 font-mono text-[11px] font-semibold ${stateColor}`}
                  >
                    {snap.tetherState} / {snap.missionMode}
                  </span>

                  <button
                    type="button"
                    onClick={onReleaseTether}
                    className="flex items-center gap-1.5 rounded-md border border-orange-400/40 bg-orange-950/60 px-2.5 py-1.5 font-medium text-orange-200 hover:bg-orange-900/60 cursor-pointer"
                  >
                    <Unlink className="w-3.5 h-3.5" />
                    <span>/tether/release</span>
                  </button>

                  <button
                    type="button"
                    onClick={onArmDock}
                    className="flex items-center gap-1.5 rounded-md border border-sky-400/40 bg-sky-950/60 px-2.5 py-1.5 font-medium text-sky-200 hover:bg-sky-900/60 cursor-pointer"
                  >
                    <Anchor className="w-3.5 h-3.5" />
                    <span>/tether/arm_dock</span>
                  </button>

                  {snap.tetherState !== 'ATTACHED' && (
                    <button
                      type="button"
                      onClick={onDockComplete}
                      className="rounded-md border border-emerald-400/40 bg-emerald-950/60 px-2.5 py-1.5 font-medium text-emerald-200 hover:bg-emerald-900/60 cursor-pointer"
                    >
                      Latch Plug
                    </button>
                  )}
                </div>

                <div className="flex flex-wrap items-center gap-4 font-mono text-[11px] text-slate-300">
                  <div>
                    <span className="text-slate-500">DIST </span>
                    {snap.buoyLink.cableDistM.toFixed(2)}m / {snap.buoyLink.restLengthM.toFixed(1)}m
                  </div>
                  <div>
                    <span className="text-slate-500">TENSION </span>
                    <span className={snap.buoyLink.tensionN > 50 ? 'text-orange-300' : 'text-amber-200'}>
                      {snap.buoyLink.tensionN.toFixed(1)} N
                    </span>
                  </div>
                  <div>
                    <span className="text-slate-500">RELAY </span>
                    <span className={snap.buoyLink.relayActive ? 'text-sky-300' : 'text-slate-400'}>
                      {snap.buoyLink.relayLabel}
                    </span>
                  </div>
                </div>

                <div className="flex w-full flex-wrap items-center justify-between gap-2 border-t border-sky-400/10 pt-2.5">
                  <div className="flex items-center gap-1.5">
                    <span className="text-[11px] text-slate-400 mr-1">Camera:</span>
                    {(['orbit', 'chase', 'top', 'side', 'buoy'] as CameraPreset[]).map((p) => (
                      <button
                        key={p}
                        type="button"
                        onClick={() => onSetCameraPreset(p)}
                        className={`rounded px-2 py-0.5 text-[11px] capitalize cursor-pointer border ${
                          cameraPreset === p
                            ? 'bg-sky-500/25 text-sky-200 border-sky-400/40'
                            : 'bg-slate-900/60 text-slate-400 border-slate-700/60 hover:text-slate-200'
                        }`}
                      >
                        {p}
                      </button>
                    ))}
                  </div>
                  <div className="flex items-center gap-2">
                    <label className="flex items-center gap-1.5 text-[11px] text-slate-300 cursor-pointer">
                      <input
                        type="checkbox"
                        checked={faults.obstacleActive}
                        onChange={(e) => onUpdateFaults({ obstacleActive: e.target.checked })}
                        className="accent-sky-400"
                      />
                      <span>Tank Obstacle</span>
                    </label>
                    <label className="flex items-center gap-1.5 text-[11px] text-slate-300 cursor-pointer">
                      <input
                        type="checkbox"
                        checked={pilotEnabled}
                        onChange={(e) => onTogglePilot(e.target.checked)}
                        className="accent-sky-400"
                      />
                      <span>Keyboard Pilot (WASD / QE / ZC)</span>
                    </label>
                  </div>
                </div>
              </div>
            )}

            {tab === 'pilot' && (
              <div className="grid grid-cols-1 md:grid-cols-2 gap-4 items-center">
                <div className="flex flex-col gap-2">
                  <div className="flex items-center justify-between">
                    <label className="flex items-center gap-2 font-medium text-slate-200 cursor-pointer">
                      <input
                        type="checkbox"
                        checked={pilotEnabled}
                        onChange={(e) => onTogglePilot(e.target.checked)}
                        className="accent-sky-400"
                      />
                      <span>Manual Wrench Override</span>
                    </label>
                    <span className="font-mono text-[11px] text-slate-400">
                      WASD Surge/Sway · Q/E Depth · Z/C Yaw
                    </span>
                  </div>

                  <div className="grid grid-cols-4 gap-1.5">
                    {(
                      [
                        ['Fwd (W)', 'surge', 1],
                        ['Rev (S)', 'surge', -1],
                        ['Left (A)', 'sway', 1],
                        ['Right (D)', 'sway', -1],
                        ['Up (E)', 'heave', 1],
                        ['Down (Q)', 'heave', -1],
                        ['Yaw L (Z)', 'yaw', 1],
                        ['Yaw R (C)', 'yaw', -1],
                      ] as const
                    ).map(([label, axis, dir]) => (
                      <button
                        key={label}
                        type="button"
                        onPointerDown={() => onPilotButton(axis, dir)}
                        onPointerUp={() => onPilotButton(axis, 0)}
                        onPointerLeave={() => onPilotButton(axis, 0)}
                        className="rounded border border-sky-400/25 bg-slate-900/90 py-1.5 text-[11px] font-mono text-slate-200 hover:bg-sky-900/50 active:bg-sky-700/60 cursor-pointer select-none"
                      >
                        {label}
                      </button>
                    ))}
                  </div>
                </div>

                <div className="flex flex-col gap-1.5">
                  <div className="flex items-center justify-between text-[11px]">
                    <span className="font-medium text-slate-300">
                      6-Thruster Allocator (/thrusters/cmd)
                    </span>
                    <span className="font-mono text-slate-400">
                      LIMIT ±{snap.thrusters.limitN.toFixed(0)} N
                      {snap.thrusters.derated ? ' (DERATED 0.6×)' : ''}
                    </span>
                  </div>
                  <div className="grid grid-cols-6 gap-2 pt-1">
                    {thrusterList.map((t) => {
                      const pct = Math.min(100, (Math.abs(t.val) / snap.thrusters.limitN) * 100);
                      const pos = t.val >= 0;
                      return (
                        <div key={t.label} className="flex flex-col items-center gap-1">
                          <div className="relative h-14 w-6 rounded bg-slate-900 border border-slate-700/70 overflow-hidden">
                            <div className="absolute left-0 right-0 top-1/2 h-px bg-slate-600/80" />
                            <div
                              className={`absolute left-0.5 right-0.5 rounded-sm ${
                                pos ? 'bg-sky-400' : 'bg-orange-400'
                              }`}
                              style={{
                                height: `${pct * 0.5}%`,
                                bottom: pos ? '50%' : undefined,
                                top: pos ? undefined : '50%',
                              }}
                            />
                          </div>
                          <span className="font-mono text-[10px] text-slate-400">{t.label}</span>
                          <span className="font-mono text-[10px] text-slate-200">
                            {t.val.toFixed(1)}
                          </span>
                        </div>
                      );
                    })}
                  </div>
                </div>
              </div>
            )}

            {tab === 'faults' && (
              <div className="grid grid-cols-1 sm:grid-cols-2 lg:grid-cols-3 gap-x-5 gap-y-2.5 items-center">
                <div className="flex flex-col gap-1">
                  <div className="flex justify-between font-mono text-[11px]">
                    <span className="text-slate-400">Raw Battery</span>
                    <span className={faults.rawBatteryPct < 30 ? 'text-orange-300' : 'text-slate-200'}>
                      {faults.rawBatteryPct.toFixed(0)}% (filt {snap.batteryFilteredPct.toFixed(1)}%)
                    </span>
                  </div>
                  <input
                    type="range"
                    min={0}
                    max={100}
                    step={1}
                    value={faults.rawBatteryPct}
                    onChange={(e) => onUpdateFaults({ rawBatteryPct: Number(e.target.value) })}
                    className="rov-slider w-full"
                  />
                </div>

                <div className="flex flex-col gap-1">
                  <div className="flex justify-between font-mono text-[11px]">
                    <span className="text-slate-400">Thermal Offset</span>
                    <span className={snap.thermal.max >= 65 ? 'text-red-300' : 'text-slate-200'}>
                      +{faults.tempOffsetC.toFixed(0)}°C (max {snap.thermal.max.toFixed(1)}°C)
                    </span>
                  </div>
                  <input
                    type="range"
                    min={0}
                    max={40}
                    step={1}
                    value={faults.tempOffsetC}
                    onChange={(e) => onUpdateFaults({ tempOffsetC: Number(e.target.value) })}
                    className="rov-slider w-full"
                  />
                </div>

                <div className="flex flex-wrap items-center gap-x-3 gap-y-1.5 text-[11px]">
                  <label className="flex items-center gap-1.5 text-slate-200 cursor-pointer">
                    <input
                      type="checkbox"
                      checked={faults.leakDetected}
                      onChange={(e) => onUpdateFaults({ leakDetected: e.target.checked })}
                      className="accent-red-500"
                    />
                    <span className={faults.leakDetected ? 'text-red-400 font-semibold' : ''}>
                      Leak Kill
                    </span>
                  </label>
                  <label className="flex items-center gap-1.5 text-slate-300 cursor-pointer">
                    <input
                      type="checkbox"
                      checked={faults.sonarStale}
                      onChange={(e) => onUpdateFaults({ sonarStale: e.target.checked })}
                      className="accent-amber-400"
                    />
                    <span>Stale Sonar</span>
                  </label>
                  <label className="flex items-center gap-1.5 text-slate-300 cursor-pointer">
                    <input
                      type="checkbox"
                      checked={faults.cameraStale}
                      onChange={(e) => onUpdateFaults({ cameraStale: e.target.checked })}
                      className="accent-amber-400"
                    />
                    <span>Stale Cam</span>
                  </label>
                  <label className="flex items-center gap-1.5 text-slate-300 cursor-pointer">
                    <input
                      type="checkbox"
                      checked={faults.detachableTether}
                      onChange={(e) => onUpdateFaults({ detachableTether: e.target.checked })}
                      className="accent-sky-400"
                    />
                    <span>Detachable</span>
                  </label>
                  <label className="flex items-center gap-1.5 text-slate-300 cursor-pointer">
                    <input
                      type="checkbox"
                      checked={faults.buoyGpsFix}
                      onChange={(e) => onUpdateFaults({ buoyGpsFix: e.target.checked })}
                      className="accent-sky-400"
                    />
                    <span>Buoy GPS Fix</span>
                  </label>
                </div>

                <div className="sm:col-span-2 lg:col-span-3 flex items-center justify-between border-t border-sky-400/10 pt-2 font-mono text-[11px]">
                  <span className={snap.safetyGateReason === 'ACTIVE' ? 'text-emerald-300' : 'text-red-300'}>
                    FLIGHT_CTRL GATE: {snap.safetyGateReason}
                  </span>
                  {snap.thermalFault && (
                    <button
                      type="button"
                      onClick={onClearThermalFault}
                      className="rounded border border-amber-400/40 bg-amber-950/60 px-2 py-0.5 text-amber-200 hover:bg-amber-900/60 cursor-pointer"
                    >
                      Clear Thermal Fault Latch
                    </button>
                  )}
                </div>
              </div>
            )}

            {tab === 'topics' && (
              <div className="grid grid-cols-1 md:grid-cols-2 gap-3 font-mono text-[11px]">
                <div className="space-y-1 text-slate-300 bg-slate-950/70 rounded border border-sky-400/15 p-2">
                  <div className="flex justify-between">
                    <span className="text-slate-500">/sensors/sonar/range_m</span>
                    <span>
                      {faults.sonarStale
                        ? 'STALE'
                        : `${snap.sonar.rangeM.toFixed(2)}m @ ${snap.sonar.pingHz.toFixed(0)}Hz`}
                    </span>
                  </div>
                  <div className="flex justify-between">
                    <span className="text-slate-500">/sensors/camera/status</span>
                    <span>
                      {snap.camera.status} ({snap.camera.fps}fps, L={snap.camera.lightLevel.toFixed(2)})
                    </span>
                  </div>
                  <div className="flex justify-between">
                    <span className="text-slate-500">/sensors/thermal/status</span>
                    <span>
                      {snap.thermal.status} (CPU {snap.thermal.cpu.toFixed(0)}° ESC {snap.thermal.esc.toFixed(0)}°)
                    </span>
                  </div>
                  <div className="flex justify-between">
                    <span className="text-slate-500">/buoy/gps/fix</span>
                    <span>
                      {snap.buoyLink.gpsStatus} · cov {snap.buoyLink.covarianceM2.toFixed(0)}m²
                    </span>
                  </div>
                  <div className="flex justify-between">
                    <span className="text-slate-500">/buoy/relay</span>
                    <span>
                      IMG={snap.buoyLink.txImg} · RNG={snap.buoyLink.txRng}
                    </span>
                  </div>
                </div>

                <div className="max-h-[96px] overflow-y-auto space-y-1 bg-slate-950/70 rounded border border-sky-400/15 p-2">
                  {snap.events.map((ev) => (
                    <div key={ev.id} className="flex gap-1.5 leading-tight">
                      <span className="text-slate-500 shrink-0">[{ev.timeS.toFixed(1)}s]</span>
                      <span
                        className={
                          ev.level === 'error'
                            ? 'text-red-400'
                            : ev.level === 'warn'
                              ? 'text-amber-300'
                              : 'text-sky-300'
                        }
                      >
                        {ev.node}:
                      </span>
                      <span className="text-slate-200">{ev.message}</span>
                    </div>
                  ))}
                </div>
              </div>
            )}
          </div>
        </div>
      )}
    </div>
  );
}
