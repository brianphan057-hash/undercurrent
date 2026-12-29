import { useEffect, useRef } from 'react';
import * as THREE from 'three';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';
import { RoomEnvironment } from 'three/examples/jsm/environments/RoomEnvironment.js';
import {
  buildBuoyModel,
  buildDroneModel,
  buildObstacleModel,
  createTankFloorTexture,
  createWallMarkerTexture,
} from '../sim/models';
import { UndercurrentSimulation } from '../sim/physics';
import {
  CameraPreset,
  FaultInjection,
  ManualPilotInput,
  SimSnapshot,
  TANK_SPEC,
} from '../sim/types';

interface TankViewportProps {
  simRef: React.MutableRefObject<UndercurrentSimulation>;
  faultsRef: React.MutableRefObject<FaultInjection>;
  pilotRef: React.MutableRefObject<ManualPilotInput>;
  cameraPreset: CameraPreset;
  onSnapshot: (snap: SimSnapshot) => void;
  onManualOrbitStart: () => void;
}

// Pre-allocated math helpers (zero GC inside animation loop)
const _vA = new THREE.Vector3();
const _vB = new THREE.Vector3();
const _vMid = new THREE.Vector3();
const _vTarget = new THREE.Vector3();
const _vCamGoal = new THREE.Vector3();
const _vForward = new THREE.Vector3();
const _vHit = new THREE.Vector3();
const _vOrigin = new THREE.Vector3();
const _euler = new THREE.Euler(0, 0, 0, 'YZX');
const _colorYellow = new THREE.Color(0xfacc15);
const _colorOrange = new THREE.Color(0xf97316);
const _colorRed = new THREE.Color(0xef4444);
const _colorCyan = new THREE.Color(0x38bdf8);

export function TankViewport({
  simRef,
  faultsRef,
  pilotRef,
  cameraPreset,
  onSnapshot,
  onManualOrbitStart,
}: TankViewportProps) {
  const mountRef = useRef<HTMLDivElement | null>(null);
  const presetRef = useRef<CameraPreset>(cameraPreset);
  const onSnapshotRef = useRef(onSnapshot);
  const onManualOrbitStartRef = useRef(onManualOrbitStart);
  const cameraTransitionActiveRef = useRef(false);

  useEffect(() => {
    presetRef.current = cameraPreset;
    cameraTransitionActiveRef.current = true;
  }, [cameraPreset]);

  useEffect(() => {
    onSnapshotRef.current = onSnapshot;
  }, [onSnapshot]);

  useEffect(() => {
    onManualOrbitStartRef.current = onManualOrbitStart;
  }, [onManualOrbitStart]);

  useEffect(() => {
    const container = mountRef.current;
    if (!container) return;

    // Detect software WebGL (SwiftShader/llvmpipe) to pace rendering cost safely
    const isSoftwareGl = (() => {
      const probe = document.createElement('canvas');
      const gl = probe.getContext('webgl2');
      if (!gl) return true;
      const ext = gl.getExtension('WEBGL_debug_renderer_info');
      const param = ext ? ext.UNMASKED_RENDERER_WEBGL : gl.RENDERER;
      const gpu = String(gl.getParameter(param));
      gl.getExtension('WEBGL_lose_context')?.loseContext();
      return /SwiftShader|llvmpipe|softpipe|Software|Basic Render/i.test(gpu);
    })();

    const renderer = new THREE.WebGLRenderer({
      antialias: !isSoftwareGl,
      powerPreference: 'high-performance',
    });
    renderer.outputColorSpace = THREE.SRGBColorSpace;
    renderer.toneMapping = THREE.ACESFilmicToneMapping;
    renderer.toneMappingExposure = 1.12;
    renderer.setPixelRatio(isSoftwareGl ? 1 : Math.min(window.devicePixelRatio, 2));
    renderer.shadowMap.enabled = !isSoftwareGl;
    renderer.shadowMap.type = THREE.PCFSoftShadowMap;
    renderer.setSize(container.clientWidth, container.clientHeight);
    container.appendChild(renderer.domElement);

    const scene = new THREE.Scene();
    scene.background = new THREE.Color(0x061f33);
    scene.fog = new THREE.Fog(0x061f33, 9.0, 29.0);

    // Studio environment reflection for brushed metals and optical glass dome
    const pmremGenerator = new THREE.PMREMGenerator(renderer);
    scene.environment = pmremGenerator.fromScene(new RoomEnvironment(), 0.04).texture;
    pmremGenerator.dispose();

    const camera = new THREE.PerspectiveCamera(
      46,
      container.clientWidth / Math.max(container.clientHeight, 1),
      0.1,
      80,
    );
    camera.position.set(5.4, 2.2, 6.2);

    const controls = new OrbitControls(camera, renderer.domElement);
    controls.enableDamping = !isSoftwareGl;
    controls.dampingFactor = 0.06;
    controls.minDistance = 1.6;
    controls.maxDistance = 18.0;
    controls.maxPolarAngle = Math.PI * 0.96;
    controls.target.set(0.2, -1.2, 0.0);
    controls.update();

    const handleControlStart = () => {
      cameraTransitionActiveRef.current = false;
      onManualOrbitStartRef.current();
    };
    controls.addEventListener('start', handleControlStart);

    // Balanced 3-point lighting matching tank_test.sdf overhead rig
    const hemiLight = new THREE.HemisphereLight(0x9bd6f0, 0x051a2b, 0.85);
    scene.add(hemiLight);

    const keyLight = new THREE.DirectionalLight(0xeef8ff, 2.1);
    keyLight.position.set(4.5, 9.5, 3.8);
    if (!isSoftwareGl) {
      keyLight.castShadow = true;
      keyLight.shadow.mapSize.set(1024, 1024);
      keyLight.shadow.camera.left = -8;
      keyLight.shadow.camera.right = 8;
      keyLight.shadow.camera.top = 8;
      keyLight.shadow.camera.bottom = -8;
      keyLight.shadow.bias = -0.0005;
      keyLight.shadow.normalBias = 0.02;
    }
    scene.add(keyLight);

    const rimLight = new THREE.DirectionalLight(0x38bdf8, 0.9);
    rimLight.position.set(-7.0, 2.0, -5.0);
    scene.add(rimLight);

    // Tank basin: 12m (X) x 8m (Z) x 4m deep (Y from -4 to 0)
    const maxAniso = renderer.capabilities.getMaxAnisotropy();
    const floorTex = createTankFloorTexture(maxAniso);
    const wallTex = createWallMarkerTexture(maxAniso);

    const floorMesh = new THREE.Mesh(
      new THREE.PlaneGeometry(TANK_SPEC.lengthX, TANK_SPEC.widthY),
      new THREE.MeshStandardMaterial({
        map: floorTex,
        roughness: 0.72,
        metalness: 0.1,
      }),
    );
    floorMesh.rotation.x = -Math.PI * 0.5;
    floorMesh.position.y = TANK_SPEC.floorZ;
    floorMesh.receiveShadow = true;
    scene.add(floorMesh);

    // Subtle translucent perimeter walls so user can inspect cleanly from outside
    const wallMat = new THREE.MeshStandardMaterial({
      map: wallTex,
      roughness: 0.55,
      metalness: 0.12,
      transparent: true,
      opacity: 0.28,
      side: THREE.DoubleSide,
      depthWrite: false,
    });

    const addWall = (w: number, h: number, x: number, y: number, z: number, ry: number) => {
      const mesh = new THREE.Mesh(new THREE.PlaneGeometry(w, h), wallMat);
      mesh.position.set(x, y, z);
      mesh.rotation.y = ry;
      scene.add(mesh);
    };
    const wallH = Math.abs(TANK_SPEC.floorZ);
    addWall(TANK_SPEC.lengthX, wallH, 0, -wallH * 0.5, -TANK_SPEC.widthY * 0.5, 0); // North
    addWall(TANK_SPEC.lengthX, wallH, 0, -wallH * 0.5, TANK_SPEC.widthY * 0.5, Math.PI); // South
    addWall(TANK_SPEC.widthY, wallH, TANK_SPEC.lengthX * 0.5, -wallH * 0.5, 0, -Math.PI * 0.5); // East
    addWall(TANK_SPEC.widthY, wallH, -TANK_SPEC.lengthX * 0.5, -wallH * 0.5, 0, Math.PI * 0.5); // West

    // Structural frame edges of the tank basin
    const tankBoxGeo = new THREE.BoxGeometry(TANK_SPEC.lengthX, wallH, TANK_SPEC.widthY);
    const tankEdges = new THREE.LineSegments(
      new THREE.EdgesGeometry(tankBoxGeo),
      new THREE.LineBasicMaterial({ color: 0x38bdf8, transparent: true, opacity: 0.42 }),
    );
    tankEdges.position.y = -wallH * 0.5;
    scene.add(tankEdges);

    // Animated translucent water surface at y = 0
    const surfaceGeo = new THREE.PlaneGeometry(TANK_SPEC.lengthX, TANK_SPEC.widthY, 24, 16);
    const surfaceMat = new THREE.MeshPhysicalMaterial({
      color: 0x168aad,
      roughness: 0.12,
      metalness: 0.08,
      transparent: true,
      opacity: 0.2,
      side: THREE.DoubleSide,
      depthWrite: false,
    });
    const surfaceMesh = new THREE.Mesh(surfaceGeo, surfaceMat);
    surfaceMesh.rotation.x = -Math.PI * 0.5;
    surfaceMesh.position.y = 0.0;
    surfaceMesh.renderOrder = 3;
    scene.add(surfaceMesh);
    const surfacePosAttr = surfaceGeo.attributes.position as THREE.BufferAttribute;

    // Subtle suspended underwater particles (depth reference)
    const particleCount = 140;
    const pPositions = new Float32Array(particleCount * 3);
    for (let i = 0; i < particleCount; i++) {
      pPositions[i * 3] = (Math.sin(i * 19.19) * 0.5) * TANK_SPEC.lengthX;
      pPositions[i * 3 + 1] = -0.25 - Math.abs(Math.sin(i * 41.73)) * 3.5;
      pPositions[i * 3 + 2] = (Math.cos(i * 73.31) * 0.5) * TANK_SPEC.widthY;
    }
    const pGeo = new THREE.BufferGeometry();
    pGeo.setAttribute('position', new THREE.BufferAttribute(pPositions, 3));
    const particles = new THREE.Points(
      pGeo,
      new THREE.PointsMaterial({
        color: 0xbae6fd,
        size: 0.038,
        transparent: true,
        opacity: 0.42,
        depthWrite: false,
      }),
    );
    scene.add(particles);

    // Build hero composite rigs
    const droneRig = buildDroneModel(isSoftwareGl);
    scene.add(droneRig.group);

    const buoyRig = buildBuoyModel();
    scene.add(buoyRig.group);

    const obstacleGroup = buildObstacleModel();
    scene.add(obstacleGroup);

    // Tether cable line + tension glow cylinder segments (updated cleanly each frame)
    const cableCurve = new THREE.QuadraticBezierCurve3(
      new THREE.Vector3(0, 0, 0),
      new THREE.Vector3(0, -0.5, 0),
      new THREE.Vector3(0, -1, 0),
    );
    const cableMat = new THREE.MeshStandardMaterial({
      color: 0xfacc15,
      emissive: new THREE.Color(0xca8a04),
      emissiveIntensity: 0.3,
      roughness: 0.42,
      metalness: 0.1,
    });
    const cableSegments = 18;
    const cableGeo = new THREE.BufferGeometry();
    const cablePoints = new Float32Array((cableSegments + 1) * 3);
    cableGeo.setAttribute('position', new THREE.BufferAttribute(cablePoints, 3));
    const cableLine = new THREE.Line(cableGeo, new THREE.LineBasicMaterial({ color: 0xfacc15 }));
    cableLine.visible = false;
    scene.add(cableLine);

    // Thick visible tether tube using instanced cylinders (zero per-frame geometry allocation!)
    const segGeo = new THREE.CylinderGeometry(0.017, 0.017, 1.0, 10);
    const cableInst = new THREE.InstancedMesh(segGeo, cableMat, cableSegments);
    cableInst.frustumCulled = false;
    scene.add(cableInst);
    const _upAxis = new THREE.Vector3(0, 1, 0);
    const _quatSeg = new THREE.Quaternion();
    const _matSeg = new THREE.Matrix4();
    const _scaleSeg = new THREE.Vector3(1, 1, 1);

    // Sonar beam ray + hit indicator dot
    const sonarLineGeo = new THREE.BufferGeometry().setFromPoints([
      new THREE.Vector3(),
      new THREE.Vector3(1, 0, 0),
    ]);
    const sonarLine = new THREE.Line(
      sonarLineGeo,
      new THREE.LineBasicMaterial({
        color: 0x38bdf8,
        transparent: true,
        opacity: 0.72,
      }),
    );
    scene.add(sonarLine);

    const sonarHitDot = new THREE.Mesh(
      new THREE.SphereGeometry(0.065, 14, 10),
      new THREE.MeshBasicMaterial({ color: 0x38bdf8 }),
    );
    scene.add(sonarHitDot);

    // Pre-compile shaders once on hardware GPU
    if (!isSoftwareGl) {
      renderer.compile(scene, camera);
    }

    const handleResize = () => {
      if (!container) return;
      const w = container.clientWidth;
      const h = Math.max(container.clientHeight, 1);
      camera.aspect = w / h;
      camera.updateProjectionMatrix();
      renderer.setSize(w, h);
    };
    window.addEventListener('resize', handleResize);

    // Continuous render loop paced properly for software WebGL
    let frameId = 0;
    let disposed = false;
    let lastTimeMs = performance.now();
    let lastHudPushMs = 0;

    function afterDraw(cb: () => void) {
      const gl = renderer.getContext() as WebGL2RenderingContext;
      const sync = gl.fenceSync(gl.SYNC_GPU_COMMANDS_COMPLETE, 0);
      gl.flush();
      const poll = () => {
        if (disposed) {
          if (sync) gl.deleteSync(sync);
          return;
        }
        const state = sync && gl.getSyncParameter(sync, gl.SYNC_STATUS);
        if (state === gl.UNSIGNALED) {
          frameId = window.setTimeout(poll, 5);
        } else {
          if (sync) gl.deleteSync(sync);
          frameId = window.setTimeout(cb, 80);
        }
      };
      frameId = window.setTimeout(poll, 5);
    }

    const tick = () => {
      if (disposed) return;
      const nowMs = performance.now();
      const dt = Math.min(0.05, Math.max(0.001, (nowMs - lastTimeMs) / 1000));
      lastTimeMs = nowMs;

      // Advance simulation physics & ROS 2 nodes
      const sim = simRef.current;
      const faults = faultsRef.current;
      const pilot = pilotRef.current;
      sim.step(dt, faults, pilot);
      const snap = sim.getSnapshot(faults);

      // Update ROV transform (ROS Z-up (x, y, z) => Three Y-up (x, z, -y))
      // ROS intrinsic ZYX (yaw->pitch->roll) maps to Three.js intrinsic YZX (Y=yaw, Z=-pitch, X=roll)
      droneRig.group.position.set(snap.drone.pos.x, snap.drone.pos.z, -snap.drone.pos.y);
      _euler.set(snap.drone.roll, snap.drone.yaw, -snap.drone.pitch, 'YZX');
      droneRig.group.quaternion.setFromEuler(_euler);
      droneRig.group.updateMatrixWorld(true);

      // Spin propellers proportionally to thruster output
      const tVals = [
        snap.thrusters.fl,
        snap.thrusters.fr,
        snap.thrusters.rl,
        snap.thrusters.rr,
        snap.thrusters.vl,
        snap.thrusters.vr,
      ];
      for (let i = 0; i < droneRig.propellers.length; i++) {
        const thrust = tVals[i];
        const speed = Math.abs(thrust) > 0.05 ? thrust * 1.4 : 0.45 * (i % 2 === 0 ? 1 : -1);
        droneRig.propellers[i].rotation.y += speed * dt;
      }

      // Update forward light bars intensity from CameraNode /lights/level
      droneRig.spotLight.intensity = 16.0 * snap.camera.lightLevel;
      for (const bar of droneRig.lightBarMeshes) {
        (bar.material as THREE.MeshStandardMaterial).emissiveIntensity =
          snap.camera.lightLevel * 2.4;
      }

      // Update tether port ring color based on state
      const portMat = droneRig.portRing.material as THREE.MeshStandardMaterial;
      if (snap.missionMode === 'ABORT') {
        portMat.color.copy(_colorRed);
        portMat.emissive.copy(_colorRed);
      } else if (snap.tetherState === 'ATTACHED') {
        portMat.color.copy(_colorYellow);
        portMat.emissive.copy(_colorYellow);
      } else if (snap.tetherState === 'DOCKING') {
        portMat.color.copy(_colorCyan);
        portMat.emissive.copy(_colorCyan);
      } else {
        portMat.color.copy(_colorOrange);
        portMat.emissive.copy(_colorOrange);
      }

      // Update Buoy transform
      buoyRig.group.position.set(snap.buoy.pos.x, snap.buoy.pos.z, -snap.buoy.pos.y);
      _euler.set(snap.buoy.roll, snap.buoy.yaw, -snap.buoy.pitch, 'YZX');
      buoyRig.group.quaternion.setFromEuler(_euler);
      buoyRig.group.updateMatrixWorld(true);

      const beaconMat = buoyRig.beaconLight.material as THREE.MeshStandardMaterial;
      if (snap.buoyLink.relayActive) {
        beaconMat.color.copy(_colorCyan);
        beaconMat.emissive.copy(_colorCyan);
      } else {
        beaconMat.color.copy(_colorOrange);
        beaconMat.emissive.copy(_colorOrange);
      }

      // Toggle obstacle visibility
      obstacleGroup.visible = faults.obstacleActive;

      // Exact world anchor positions straight from the scene graph so the tether has zero gap
      buoyRig.outletCollar.getWorldPosition(_vA);
      droneRig.tetherPlug.visible = snap.tetherState === 'ATTACHED';

      if (snap.tetherState === 'ATTACHED') {
        droneRig.tetherPlug.getWorldPosition(_vB);
        const slack = Math.max(0, snap.buoyLink.restLengthM - snap.buoyLink.cableDistM);
        _vMid.addVectors(_vA, _vB).multiplyScalar(0.5);
        _vMid.y = Math.min(-0.04, _vMid.y - Math.min(0.65, slack * 0.72));
        // Shift cable color smoothly from yellow → orange → red with tension
        const tFrac = Math.min(1, snap.buoyLink.tensionN / 85.0);
        cableMat.color.copy(_colorYellow).lerp(_colorOrange, tFrac);
        cableMat.emissive.copy(_colorYellow).lerp(_colorRed, tFrac * 0.7);
      } else {
        // Dangling short tether beneath buoy
        _vB.set(
          _vA.x + Math.sin(snap.simTimeS * 0.9) * 0.09,
          _vA.y - 1.05,
          _vA.z + Math.cos(snap.simTimeS * 0.7) * 0.07,
        );
        _vMid.addVectors(_vA, _vB).multiplyScalar(0.5);
        _vMid.x += Math.sin(snap.simTimeS * 1.1) * 0.08;
        cableMat.color.copy(_colorYellow);
        cableMat.emissive.setHex(0x854d0e);
      }
      cableCurve.v0.copy(_vA);
      cableCurve.v1.copy(_vMid);
      cableCurve.v2.copy(_vB);

      for (let i = 0; i < cableSegments; i++) {
        const u0 = i / cableSegments;
        const u1 = (i + 1) / cableSegments;
        const p0 = cableCurve.getPoint(u0, _vOrigin);
        const p1 = cableCurve.getPoint(u1, _vHit);
        _vForward.subVectors(p1, p0);
        const len = Math.max(_vForward.length(), 0.001);
        _vForward.divideScalar(len);
        _quatSeg.setFromUnitVectors(_upAxis, _vForward);
        _vMid.addVectors(p0, p1).multiplyScalar(0.5);
        _scaleSeg.set(1, len + 0.016, 1);
        _matSeg.compose(_vMid, _quatSeg, _scaleSeg);
        cableInst.setMatrixAt(i, _matSeg);
      }
      cableInst.instanceMatrix.needsUpdate = true;

      // Update sonar beam ray + hit marker
      if (snap.sonar.hitPointRos && !faults.sonarStale) {
        sonarLine.visible = true;
        sonarHitDot.visible = true;
        _vOrigin.set(0.305, -0.09, 0).applyQuaternion(droneRig.group.quaternion).add(droneRig.group.position);
        _vHit.set(snap.sonar.hitPointRos.x, snap.sonar.hitPointRos.z, -snap.sonar.hitPointRos.y);
        const arr = sonarLineGeo.attributes.position as THREE.BufferAttribute;
        arr.setXYZ(0, _vOrigin.x, _vOrigin.y, _vOrigin.z);
        arr.setXYZ(1, _vHit.x, _vHit.y, _vHit.z);
        arr.needsUpdate = true;
        sonarHitDot.position.copy(_vHit);
        const close = snap.sonar.rangeM < 1.5;
        (sonarLine.material as THREE.LineBasicMaterial).color.copy(close ? _colorRed : _colorCyan);
        (sonarHitDot.material as THREE.MeshBasicMaterial).color.copy(close ? _colorRed : _colorCyan);
      } else {
        sonarLine.visible = false;
        sonarHitDot.visible = false;
      }

      // Gentle animated ripples on water surface
      const t = snap.simTimeS;
      for (let i = 0; i < surfacePosAttr.count; i++) {
        const px = surfacePosAttr.getX(i);
        const py = surfacePosAttr.getY(i);
        const dz = Math.sin(px * 0.7 + t * 1.4) * 0.025 + Math.cos(py * 0.8 + t * 1.1) * 0.02;
        surfacePosAttr.setZ(i, dz);
      }
      surfacePosAttr.needsUpdate = true;

      // Smooth damped camera preset transitions (cleared on user drag)
      const preset = presetRef.current;
      if (preset !== 'orbit' || cameraTransitionActiveRef.current) {
        const dp = droneRig.group.position;
        if (preset === 'chase') {
          _vTarget.set(dp.x, dp.y + 0.1, dp.z);
          _vCamGoal
            .set(-2.3, 0.75, 0.5)
            .applyAxisAngle(_upAxis, snap.drone.yaw)
            .add(dp);
        } else if (preset === 'top') {
          _vTarget.set(0, -1.2, 0);
          _vCamGoal.set(0.01, 9.2, 0.25);
        } else if (preset === 'side') {
          _vTarget.set(0.4, -1.35, 0);
          _vCamGoal.set(0.4, -0.7, 9.5);
        } else if (preset === 'buoy') {
          _vTarget.set(buoyRig.group.position.x, -0.45, buoyRig.group.position.z);
          _vCamGoal.set(buoyRig.group.position.x + 2.2, 0.85, buoyRig.group.position.z + 2.6);
        } else {
          _vTarget.set(0.2, -1.2, 0);
          _vCamGoal.set(5.4, 2.2, 6.2);
        }
        const lambda = preset === 'chase' ? 5.0 : 4.0;
        controls.target.x = THREE.MathUtils.damp(controls.target.x, _vTarget.x, lambda, dt);
        controls.target.y = THREE.MathUtils.damp(controls.target.y, _vTarget.y, lambda, dt);
        controls.target.z = THREE.MathUtils.damp(controls.target.z, _vTarget.z, lambda, dt);
        camera.position.x = THREE.MathUtils.damp(camera.position.x, _vCamGoal.x, lambda, dt);
        camera.position.y = THREE.MathUtils.damp(camera.position.y, _vCamGoal.y, lambda, dt);
        camera.position.z = THREE.MathUtils.damp(camera.position.z, _vCamGoal.z, lambda, dt);
        if (preset === 'orbit' && camera.position.distanceTo(_vCamGoal) < 0.08) {
          cameraTransitionActiveRef.current = false;
        }
      }

      controls.update();
      renderer.render(scene, camera);

      // Push telemetry snapshot to React at ~12 Hz to keep UI responsive without thrashing
      if (nowMs - lastHudPushMs > 85) {
        lastHudPushMs = nowMs;
        onSnapshotRef.current(snap);
      }

      if (isSoftwareGl) {
        afterDraw(tick);
      } else {
        frameId = requestAnimationFrame(tick);
      }
    };

    if (isSoftwareGl) {
      tick();
    } else {
      frameId = requestAnimationFrame(tick);
    }

    return () => {
      disposed = true;
      cancelAnimationFrame(frameId);
      clearTimeout(frameId);
      controls.removeEventListener('start', handleControlStart);
      controls.dispose();
      window.removeEventListener('resize', handleResize);
      floorTex.dispose();
      wallTex.dispose();
      surfaceGeo.dispose();
      tankBoxGeo.dispose();
      pGeo.dispose();
      segGeo.dispose();
      cableGeo.dispose();
      sonarLineGeo.dispose();
      renderer.dispose();
      if (renderer.domElement.parentNode === container) {
        container.removeChild(renderer.domElement);
      }
    };
  }, [simRef, faultsRef, pilotRef]);

  return <div ref={mountRef} className="w-full h-full cursor-grab active:cursor-grabbing" />;
}
