import * as THREE from 'three';
import { BUOY_SPEC, DRONE_SPEC, OBSTACLE_SPEC, TANK_SPEC } from './types';

export interface DroneRig {
  group: THREE.Group;
  propellers: THREE.Mesh[];
  lightBarMeshes: THREE.Mesh[];
  spotLight: THREE.SpotLight;
  spotTarget: THREE.Object3D;
  portRing: THREE.Mesh;
  tetherPlug: THREE.Mesh;
}

export interface BuoyRig {
  group: THREE.Group;
  beaconLight: THREE.Mesh;
  outletCollar: THREE.Mesh;
}

/** Generate a crisp calibration-grid tile texture for the tank basin floor. */
export function createTankFloorTexture(maxAnisotropy: number): THREE.CanvasTexture {
  const size = 512;
  const canvas = document.createElement('canvas');
  canvas.width = size;
  canvas.height = size;
  const ctx = canvas.getContext('2d')!;

  // Deep teal concrete/epoxy pool base
  ctx.fillStyle = '#0b2d3f';
  ctx.fillRect(0, 0, size, size);

  // Subtle speckle noise for realism
  for (let i = 0; i < 1800; i++) {
    const x = (Math.sin(i * 12.9898) * 43758.5453) % 1;
    const y = (Math.sin(i * 78.233) * 43758.5453) % 1;
    const rx = Math.abs(x) * size;
    const ry = Math.abs(y) * size;
    ctx.fillStyle = i % 2 === 0 ? 'rgba(120, 200, 230, 0.04)' : 'rgba(2, 16, 26, 0.08)';
    ctx.fillRect(rx, ry, 2, 2);
  }

  // Minor grid lines
  ctx.strokeStyle = 'rgba(56, 189, 248, 0.14)';
  ctx.lineWidth = 1;
  const minor = size / 8;
  for (let i = 1; i < 8; i++) {
    ctx.beginPath();
    ctx.moveTo(i * minor, 0);
    ctx.lineTo(i * minor, size);
    ctx.stroke();
    ctx.beginPath();
    ctx.moveTo(0, i * minor);
    ctx.lineTo(size, i * minor);
    ctx.stroke();
  }

  // Major tile seam border
  ctx.strokeStyle = 'rgba(125, 211, 252, 0.32)';
  ctx.lineWidth = 3;
  ctx.strokeRect(1.5, 1.5, size - 3, size - 3);

  // Center calibration cross
  ctx.strokeStyle = 'rgba(186, 230, 253, 0.18)';
  ctx.lineWidth = 2;
  ctx.beginPath();
  ctx.moveTo(size * 0.5 - 12, size * 0.5);
  ctx.lineTo(size * 0.5 + 12, size * 0.5);
  ctx.moveTo(size * 0.5, size * 0.5 - 12);
  ctx.lineTo(size * 0.5, size * 0.5 + 12);
  ctx.stroke();

  const tex = new THREE.CanvasTexture(canvas);
  tex.wrapS = THREE.RepeatWrapping;
  tex.wrapT = THREE.RepeatWrapping;
  tex.repeat.set(TANK_SPEC.lengthX / 2, TANK_SPEC.widthY / 2);
  tex.colorSpace = THREE.SRGBColorSpace;
  tex.anisotropy = Math.min(maxAnisotropy, 8);
  return tex;
}

/** Generate subtle depth-ruler texture for tank walls. */
export function createWallMarkerTexture(maxAnisotropy: number): THREE.CanvasTexture {
  const w = 512;
  const h = 256;
  const canvas = document.createElement('canvas');
  canvas.width = w;
  canvas.height = h;
  const ctx = canvas.getContext('2d')!;

  const grad = ctx.createLinearGradient(0, 0, 0, h);
  grad.addColorStop(0, '#0f4460');
  grad.addColorStop(0.5, '#0a2f46');
  grad.addColorStop(1, '#061d2e');
  ctx.fillStyle = grad;
  ctx.fillRect(0, 0, w, h);

  // Horizontal meter depth lines (0m, -1m, -2m, -3m, -4m)
  ctx.font = 'bold 14px ui-monospace, monospace';
  ctx.fillStyle = 'rgba(186, 230, 253, 0.55)';
  ctx.strokeStyle = 'rgba(125, 211, 252, 0.25)';
  ctx.lineWidth = 2;
  for (let m = 1; m <= 3; m++) {
    const y = (m / 4) * h;
    ctx.beginPath();
    ctx.moveTo(0, y);
    ctx.lineTo(w, y);
    ctx.stroke();
    ctx.fillText(`-${m}.0m`, 14, y - 6);
    ctx.fillText(`-${m}.0m`, w - 62, y - 6);
  }

  // Vertical bays
  ctx.strokeStyle = 'rgba(125, 211, 252, 0.14)';
  ctx.lineWidth = 1.5;
  for (let i = 1; i < 6; i++) {
    const x = (i / 6) * w;
    ctx.beginPath();
    ctx.moveTo(x, 0);
    ctx.lineTo(x, h);
    ctx.stroke();
  }

  const tex = new THREE.CanvasTexture(canvas);
  tex.colorSpace = THREE.SRGBColorSpace;
  tex.anisotropy = Math.min(maxAnisotropy, 8);
  return tex;
}

/**
 * Multi-part procedural LIFELINE ROV matching `drone.urdf.xacro`:
 * Length 0.61m (+X forward), Width 0.645m (Z in Three.js), Height 0.24m (Y in Three.js).
 */
export function buildDroneModel(isSoftwareGl: boolean): DroneRig {
  const group = new THREE.Group();
  const propellers: THREE.Mesh[] = [];
  const lightBarMeshes: THREE.Mesh[] = [];

  const frameWhite = new THREE.MeshStandardMaterial({
    color: 0xeaf0f6,
    roughness: 0.34,
    metalness: 0.12,
  });
  const accentOrange = new THREE.MeshStandardMaterial({
    color: 0xf26b21,
    roughness: 0.42,
    metalness: 0.15,
  });
  const hullDark = new THREE.MeshStandardMaterial({
    color: 0x242a32,
    roughness: 0.38,
    metalness: 0.55,
  });
  const thrusterMetal = new THREE.MeshStandardMaterial({
    color: 0x161a20,
    roughness: 0.28,
    metalness: 0.78,
  });
  const anodizedBlue = new THREE.MeshStandardMaterial({
    color: 0x1e6091,
    roughness: 0.25,
    metalness: 0.85,
  });
  const bladeMat = new THREE.MeshStandardMaterial({
    color: 0x94a3b8,
    roughness: 0.35,
    metalness: 0.8,
  });
  const lightMat = new THREE.MeshStandardMaterial({
    color: 0xffffff,
    emissive: new THREE.Color(0xdbeafe),
    emissiveIntensity: 2.2,
    roughness: 0.15,
    metalness: 0.05,
  });
  const glassDomeMat = new THREE.MeshPhysicalMaterial({
    color: 0x0ea5e9,
    roughness: 0.06,
    metalness: 0.05,
    transparent: true,
    opacity: isSoftwareGl ? 0.45 : 0.75,
    clearcoat: 1.0,
    clearcoatRoughness: 0.08,
  });

  // 1. Primary buoyancy syntactic foam side rails (beveled silhouette)
  const L = DRONE_SPEC.length; // 0.61 (X)
  const W = DRONE_SPEC.width; // 0.645 (Z)
  const H = DRONE_SPEC.height; // 0.24 (Y)

  const railGeo = new THREE.BoxGeometry(L, 0.09, 0.12);
  const leftRail = new THREE.Mesh(railGeo, frameWhite);
  leftRail.position.set(0, 0.055, -W * 0.34);
  leftRail.castShadow = true;
  leftRail.receiveShadow = true;
  group.add(leftRail);

  const rightRail = new THREE.Mesh(railGeo, frameWhite);
  rightRail.position.set(0, 0.055, W * 0.34);
  rightRail.castShadow = true;
  rightRail.receiveShadow = true;
  group.add(rightRail);

  // High-vis safety orange side trim stripes
  const stripeGeo = new THREE.BoxGeometry(L * 0.86, 0.024, 0.126);
  for (const sz of [-W * 0.34, W * 0.34]) {
    const stripe = new THREE.Mesh(stripeGeo, accentOrange);
    stripe.position.set(0, 0.06, sz);
    group.add(stripe);
  }

  // Lower skid frame plates (protects belly & thrusters)
  const skidGeo = new THREE.BoxGeometry(L * 0.94, 0.022, 0.055);
  for (const sz of [-W * 0.32, W * 0.32]) {
    const skid = new THREE.Mesh(skidGeo, hullDark);
    skid.position.set(0, -H * 0.44, sz);
    skid.castShadow = true;
    group.add(skid);
  }
  const crossBraceGeo = new THREE.BoxGeometry(0.05, 0.022, W * 0.68);
  for (const sx of [-L * 0.34, L * 0.34]) {
    const brace = new THREE.Mesh(crossBraceGeo, hullDark);
    brace.position.set(sx, -H * 0.44, 0);
    group.add(brace);
  }

  // Corner vertical struts
  const strutGeo = new THREE.CylinderGeometry(0.014, 0.014, H * 0.82, 10);
  for (const sx of [-L * 0.34, L * 0.34]) {
    for (const sz of [-W * 0.32, W * 0.32]) {
      const strut = new THREE.Mesh(strutGeo, hullDark);
      strut.position.set(sx, -0.01, sz);
      group.add(strut);
    }
  }

  // 2. Central sealed electronics hull / pressure cylinder + upper battery shroud
  const shroud = new THREE.Mesh(new THREE.BoxGeometry(0.42, 0.11, 0.36), hullDark);
  shroud.position.set(-0.01, 0.04, 0);
  shroud.castShadow = true;
  shroud.receiveShadow = true;
  group.add(shroud);

  const pressureCyl = new THREE.Mesh(
    new THREE.CylinderGeometry(0.082, 0.082, 0.44, 24),
    anodizedBlue,
  );
  pressureCyl.rotation.z = Math.PI * 0.5;
  pressureCyl.position.set(0.01, -0.035, 0);
  pressureCyl.castShadow = true;
  group.add(pressureCyl);

  // Rear endcap ring
  const rearCap = new THREE.Mesh(new THREE.CylinderGeometry(0.088, 0.088, 0.03, 24), thrusterMetal);
  rearCap.rotation.z = Math.PI * 0.5;
  rearCap.position.set(-0.215, -0.035, 0);
  group.add(rearCap);

  // 3. Forward optical camera dome + sonar transducer housing (at +X = half_x = 0.305)
  const camBezel = new THREE.Mesh(new THREE.CylinderGeometry(0.068, 0.072, 0.035, 24), thrusterMetal);
  camBezel.rotation.z = Math.PI * 0.5;
  camBezel.position.set(0.24, -0.035, 0);
  group.add(camBezel);

  const camDome = new THREE.Mesh(
    new THREE.SphereGeometry(0.062, 24, 16, 0, Math.PI * 2, 0, Math.PI * 0.55),
    glassDomeMat,
  );
  camDome.rotation.z = -Math.PI * 0.5;
  camDome.position.set(0.252, -0.035, 0);
  camDome.renderOrder = 2;
  group.add(camDome);

  // Forward sonar transducer pod (ROS offset: +0.305, 0, -0.09)
  const sonarPod = new THREE.Mesh(new THREE.CylinderGeometry(0.026, 0.028, 0.06, 16), thrusterMetal);
  sonarPod.rotation.z = Math.PI * 0.5;
  sonarPod.position.set(0.27, -0.088, 0);
  group.add(sonarPod);
  const sonarFace = new THREE.Mesh(new THREE.CylinderGeometry(0.022, 0.022, 0.01, 16), accentOrange);
  sonarFace.rotation.z = Math.PI * 0.5;
  sonarFace.position.set(0.302, -0.088, 0);
  group.add(sonarFace);

  // 4. Dual forward LED light bars (ROS y = ±0.14 => Three z = ∓0.14)
  const lightBarGeo = new THREE.BoxGeometry(0.03, 0.026, 0.11);
  for (const lz of [-0.14, 0.14]) {
    const housing = new THREE.Mesh(new THREE.BoxGeometry(0.038, 0.036, 0.122), thrusterMetal);
    housing.position.set(0.28, 0.085, lz);
    group.add(housing);

    const bar = new THREE.Mesh(lightBarGeo, lightMat.clone());
    bar.position.set(0.292, 0.085, lz);
    group.add(bar);
    lightBarMeshes.push(bar);
  }

  // Forward illumination SpotLight
  const spotLight = new THREE.SpotLight(0xdbf4ff, 14, 14, Math.PI * 0.28, 0.55, 1.4);
  spotLight.position.set(0.32, 0.05, 0);
  const spotTarget = new THREE.Object3D();
  spotTarget.position.set(4.5, -0.25, 0);
  group.add(spotLight);
  group.add(spotTarget);
  spotLight.target = spotTarget;

  // 5. Tether latching port collar (ROS: x=-0.12, y=0, z=+0.12 => Three: x=-0.12, y=0.12, z=0)
  const portBase = new THREE.Mesh(new THREE.CylinderGeometry(0.056, 0.068, 0.035, 20), thrusterMetal);
  portBase.position.set(-0.12, 0.105, 0);
  group.add(portBase);

  const portRingMat = new THREE.MeshStandardMaterial({
    color: 0xfacc15,
    emissive: new THREE.Color(0xfacc15),
    emissiveIntensity: 0.45,
    roughness: 0.3,
    metalness: 0.4,
  });
  const portRing = new THREE.Mesh(new THREE.TorusGeometry(0.044, 0.008, 12, 24), portRingMat);
  portRing.rotation.x = Math.PI * 0.5;
  portRing.position.set(-0.12, 0.122, 0);
  group.add(portRing);

  // Strain-relief plug seated right inside the tether port when ATTACHED
  const tetherPlug = new THREE.Mesh(
    new THREE.CylinderGeometry(0.022, 0.032, 0.055, 16),
    new THREE.MeshStandardMaterial({
      color: 0xfacc15,
      emissive: new THREE.Color(0xca8a04),
      emissiveIntensity: 0.25,
      roughness: 0.35,
      metalness: 0.2,
    }),
  );
  tetherPlug.position.set(-0.12, 0.135, 0);
  group.add(tetherPlug);

  // 6. Thruster helper (4 vectored corner + 2 mid-body vertical)
  const addThruster = (
    x: number,
    y: number,
    z: number,
    rotY: number,
    vertical: boolean,
  ) => {
    const tGroup = new THREE.Group();
    tGroup.position.set(x, y, z);
    if (vertical) {
      // Nozzle axis vertical along Y
    } else {
      tGroup.rotation.y = rotY;
      tGroup.rotation.z = Math.PI * 0.5;
    }

    const shroudMesh = new THREE.Mesh(
      new THREE.CylinderGeometry(0.052, 0.052, 0.088, 18, 1, true),
      thrusterMetal,
    );
    shroudMesh.material = thrusterMetal.clone();
    shroudMesh.material.side = THREE.DoubleSide;
    tGroup.add(shroudMesh);

    const lipGeo = new THREE.TorusGeometry(0.052, 0.006, 8, 20);
    for (const ly of [-0.042, 0.042]) {
      const lip = new THREE.Mesh(lipGeo, thrusterMetal);
      lip.rotation.x = Math.PI * 0.5;
      lip.position.y = ly;
      tGroup.add(lip);
    }

    const hub = new THREE.Mesh(new THREE.CylinderGeometry(0.015, 0.015, 0.06, 12), anodizedBlue);
    tGroup.add(hub);

    // 3-blade rotor proxy for smooth visual spinning
    const rotor = new THREE.Mesh(new THREE.BoxGeometry(0.084, 0.006, 0.018), bladeMat);
    tGroup.add(rotor);
    propellers.push(rotor);

    group.add(tGroup);
  };

  const hx = L * 0.5 - 0.03;
  const hz = W * 0.5;
  // ROS: [0] fl (+x, +y => Three +x, -z), [1] fr, [2] rl, [3] rr
  addThruster(hx, -0.02, -hz, -Math.PI * 0.25, false); // fl
  addThruster(hx, -0.02, hz, Math.PI * 0.25, false); // fr
  addThruster(-hx, -0.02, -hz, Math.PI * 0.25, false); // rl
  addThruster(-hx, -0.02, hz, -Math.PI * 0.25, false); // rr
  // [4] mid_left_vert, [5] mid_right_vert
  addThruster(0, -0.02, -hz, 0, true);
  addThruster(0, -0.02, hz, 0, true);

  return { group, propellers, lightBarMeshes, spotLight, spotTarget, portRing, tetherPlug };
}

/**
 * Multi-part surface buoy matching `buoy_tether.urdf.xacro`:
 * Float cylinder radius 0.22m x 0.09m, orange mast 0.32m tall, bottom cable outlet.
 */
export function buildBuoyModel(): BuoyRig {
  const group = new THREE.Group();

  const floatWhite = new THREE.MeshStandardMaterial({
    color: 0xf4f6f9,
    roughness: 0.35,
    metalness: 0.08,
  });
  const trimOrange = new THREE.MeshStandardMaterial({
    color: 0xf97316,
    roughness: 0.32,
    metalness: 0.12,
  });
  const darkCollar = new THREE.MeshStandardMaterial({
    color: 0x1e293b,
    roughness: 0.35,
    metalness: 0.65,
  });
  const beaconMat = new THREE.MeshStandardMaterial({
    color: 0x38bdf8,
    emissive: new THREE.Color(0x38bdf8),
    emissiveIntensity: 1.6,
    roughness: 0.15,
    metalness: 0.1,
  });

  // Main float body
  const body = new THREE.Mesh(
    new THREE.CylinderGeometry(BUOY_SPEC.radius, BUOY_SPEC.radius * 0.94, BUOY_SPEC.height, 28),
    floatWhite,
  );
  body.castShadow = true;
  body.receiveShadow = true;
  group.add(body);

  // Orange bumper band
  const band = new THREE.Mesh(
    new THREE.TorusGeometry(BUOY_SPEC.radius + 0.004, 0.014, 12, 32),
    trimOrange,
  );
  band.rotation.x = Math.PI * 0.5;
  band.position.y = 0.012;
  group.add(band);

  // Top GPS puck housing
  const gpsDome = new THREE.Mesh(new THREE.CylinderGeometry(0.068, 0.075, 0.032, 20), darkCollar);
  gpsDome.position.y = 0.056;
  group.add(gpsDome);

  // Vertical antenna mast
  const mast = new THREE.Mesh(
    new THREE.CylinderGeometry(0.012, 0.015, BUOY_SPEC.mastHeight, 14),
    trimOrange,
  );
  mast.position.y = 0.18;
  mast.castShadow = true;
  group.add(mast);

  // Tip beacon lamp (static emissive glow, no pulse)
  const beaconLight = new THREE.Mesh(new THREE.SphereGeometry(0.022, 16, 12), beaconMat);
  beaconLight.position.y = 0.35;
  group.add(beaconLight);

  // Bottom tether outlet collar (ROS z = -0.045 => Three y = -0.045)
  const outletCollar = new THREE.Mesh(
    new THREE.CylinderGeometry(0.032, 0.026, 0.05, 16),
    darkCollar,
  );
  outletCollar.position.y = BUOY_SPEC.outletOffset.z;
  group.add(outletCollar);

  return { group, beaconLight, outletCollar };
}

/** Optional cylindrical test obstacle inside the tank for testing sonar STATION_KEEP. */
export function buildObstacleModel(): THREE.Group {
  const group = new THREE.Group();
  const mat = new THREE.MeshStandardMaterial({
    color: 0xea580c,
    roughness: 0.45,
    metalness: 0.25,
  });
  const stripeMat = new THREE.MeshStandardMaterial({
    color: 0xe2e8f0,
    roughness: 0.4,
    metalness: 0.1,
  });

  const cyl = new THREE.Mesh(
    new THREE.CylinderGeometry(OBSTACLE_SPEC.radius, OBSTACLE_SPEC.radius, OBSTACLE_SPEC.height, 24),
    mat,
  );
  cyl.castShadow = true;
  cyl.receiveShadow = true;
  group.add(cyl);

  for (const sy of [-0.65, 0.0, 0.65]) {
    const ring = new THREE.Mesh(
      new THREE.CylinderGeometry(
        OBSTACLE_SPEC.radius + 0.008,
        OBSTACLE_SPEC.radius + 0.008,
        0.16,
        24,
      ),
      stripeMat,
    );
    ring.position.y = sy;
    group.add(ring);
  }

  // ROS (x, y, z) => Three (x, z, -y)
  group.position.set(OBSTACLE_SPEC.pos.x, OBSTACLE_SPEC.pos.z, -OBSTACLE_SPEC.pos.y);
  return group;
}
