import * as THREE from 'three';

/**
 * IndustrialCollisionEngine.js
 *
 * Multi-Body Industrial Collision Detection & Safe Guard Engine (Yaskawa FSU / FANUC DCS / KUKA SafeOperation)
 * Protects all 3 robots (ArticulatedArm6DOF, HeavyPalletizerRobot, DeltaRobot3D) during BOTH Teach/Jog & Auto:
 * - Multi-link world-space collision envelopes (EOAT / Suction Cups, Wrist, Forearm, Lower Arm)
 * - Static & Dynamic Obstacle AABBs (Conveyors 1/2/3, Side Rails, Sealer, Fences, Cabinet, Pedestals, AGV Deck)
 * - Robot-to-Robot mutual interference & Self-Collision checks
 * - Mode 1: FSU_GUARD  — Binary-search clamps motion right at surface boundary, blocks penetration, allows safe retraction
 * - Mode 2: SHOCK_LOCK — Halts on impact, latches ALM-4315 collision lock, drops Servo, requires [RESET VA CHẠM]
 */
export class IndustrialCollisionEngine {
  constructor(app) {
    this.app = app;
    this.scene = app ? app.scene : null;

    this.enabled = true;
    this.mode = 'FSU_GUARD'; // 'FSU_GUARD' | 'SHOCK_LOCK'
    this.showSafetyZones = false;

    this.latchedAlarms = {
      arm6dof: null,
      palletizer: null,
      delta: null
    };

    this._lastSoundTime = 0;
    this._highlightTimer = 0;
    this._activeHitObstacleId = null;

    // Pre-allocated scratch vectors
    this._vTmp1 = new THREE.Vector3();
    this._vTmp2 = new THREE.Vector3();
    this._vTmp3 = new THREE.Vector3();
    this._closest = new THREE.Vector3();

    this.obstacles = this.buildObstacleZones();
    this._visualGroup = null;
    this._zoneWireframes = new Map();
    this._impactGroup = null;
    this._impactSphere = null;
    this._impactRing = null;

    if (this.scene) {
      this._initVisualHelpers();
    }
  }

  buildObstacleZones() {
    const defs = [
      // Conveyors 1 & 2 (Main Packaging Table)
      {
        id: 'conv1_bed',
        name: 'Băng tải 1 (Cấp phôi)',
        min: [-1.66, 0.0, -0.54],
        max: [4.16, 0.865, -0.07],
        robots: ['arm6dof', 'delta', 'palletizer'],
        category: 'conveyor'
      },
      {
        id: 'conv2_bed',
        name: 'Băng tải 2 (Ghép cụm)',
        min: [-1.66, 0.0, -0.07],
        max: [4.16, 0.865, 0.40],
        robots: ['arm6dof', 'delta', 'palletizer'],
        category: 'conveyor'
      },
      {
        id: 'conv12_rail_rear',
        name: 'Thành sau Băng tải 1',
        min: [-1.66, 0.85, -0.56],
        max: [4.15, 0.892, -0.515],
        robots: ['arm6dof', 'delta'],
        category: 'rail'
      },
      {
        id: 'conv12_rail_center',
        name: 'Thanh chia Băng tải 1-2',
        min: [-1.65, 0.85, -0.085],
        max: [4.15, 0.888, -0.055],
        robots: ['arm6dof', 'delta'],
        category: 'rail'
      },
      {
        id: 'conv12_rail_front',
        name: 'Thành trước Băng tải 2',
        min: [-1.65, 0.85, 0.375],
        max: [4.15, 0.892, 0.41],
        robots: ['arm6dof', 'delta'],
        category: 'rail'
      },
      {
        id: 'conv2_endstop',
        name: 'Cữ chặn cuối Băng tải 2',
        min: [-1.64, 0.85, -0.02],
        max: [-1.60, 0.898, 0.38],
        robots: ['arm6dof'],
        category: 'rail'
      },

      // Conveyor 3 (Carton Box Roller Line)
      {
        id: 'conv3_bed',
        name: 'Băng tải 3 (Thùng Carton)',
        min: [-4.11, 0.0, -1.72],
        max: [0.51, 0.740, -1.18],
        robots: ['arm6dof', 'palletizer'],
        category: 'conveyor'
      },
      {
        id: 'conv3_rail_front',
        name: 'Thành trước Băng tải 3',
        min: [-4.10, 0.63, -1.215],
        max: [0.50, 0.788, -1.175],
        robots: ['arm6dof', 'palletizer'],
        category: 'rail'
      },
      {
        id: 'conv3_rail_rear',
        name: 'Thành sau Băng tải 3',
        min: [-4.10, 0.63, -1.725],
        max: [0.50, 0.788, -1.685],
        robots: ['arm6dof', 'palletizer'],
        category: 'rail'
      },
      {
        id: 'sealer_frame',
        name: 'Máy dán nắp thùng Carton',
        min: [-2.65, 0.72, -1.80],
        max: [-2.15, 1.55, -1.10],
        robots: ['arm6dof', 'palletizer'],
        category: 'machine'
      },

      // Floor, Safety Fence & Electrical Cabinet
      {
        id: 'factory_floor',
        name: 'Sàn nhà xưởng',
        min: [-12.0, -0.50, -8.0],
        max: [12.0, 0.035, 8.0],
        robots: ['arm6dof', 'palletizer', 'delta'],
        category: 'floor'
      },
      {
        id: 'fence_front',
        name: 'Hàng rào an toàn (Trước)',
        min: [-6.10, 0.0, 0.67],
        max: [4.15, 2.25, 0.78],
        robots: ['arm6dof', 'palletizer', 'delta'],
        category: 'fence'
      },
      {
        id: 'fence_rear',
        name: 'Hàng rào an toàn (Sau)',
        min: [-6.10, 0.0, -2.15],
        max: [4.15, 2.25, -2.02],
        robots: ['arm6dof', 'palletizer', 'delta'],
        category: 'fence'
      },
      {
        id: 'fence_right',
        name: 'Hàng rào an toàn (Phải)',
        min: [4.07, 0.0, -2.05],
        max: [4.20, 2.25, 0.70],
        robots: ['delta'],
        category: 'fence'
      },
      {
        id: 'control_cabinet',
        name: 'Tủ điện chính Yaskawa',
        min: [-0.15, 0.0, -2.60],
        max: [1.25, 2.05, -1.78],
        robots: ['arm6dof', 'delta'],
        category: 'machine'
      },

      // Self-Collision Pedestals (only upper links check own pedestal)
      {
        id: 'arm_pedestal',
        name: 'Bệ đế Robot Arm 6-DOF',
        min: [-1.46, 0.0, -1.07],
        max: [-1.04, 0.70, -0.65],
        robots: ['arm6dof', 'delta', 'palletizer'],
        selfRobot: 'arm6dof',
        category: 'pedestal'
      },
      {
        id: 'pal_pedestal',
        name: 'Bệ đế Robot Palletizer',
        min: [-4.82, 0.0, -0.97],
        max: [-4.18, 0.58, -0.33],
        robots: ['palletizer', 'arm6dof'],
        selfRobot: 'palletizer',
        category: 'pedestal'
      },

      // Dynamic AGV Deck
      {
        id: 'agv_deck',
        name: 'Xe tự hành AGV & Sàn Pallet',
        min: [-5.88, 0.0, -1.93],
        max: [-4.52, 0.565, -0.97],
        robots: ['palletizer'],
        category: 'agv',
        dynamic: true
      }
    ];

    return defs.map(d => ({
      ...d,
      box: new THREE.Box3(
        new THREE.Vector3(d.min[0], d.min[1], d.min[2]),
        new THREE.Vector3(d.max[0], d.max[1], d.max[2])
      )
    }));
  }

  updateDynamicObstacles() {
    const agvZone = this.obstacles.find(o => o.id === 'agv_deck');
    const agvMesh = this.app?.factory?.agvGroup;
    if (agvZone && agvMesh) {
      const p = agvMesh.position;
      agvZone.box.min.set(p.x - 0.68, 0.0, p.z - 0.48);
      agvZone.box.max.set(p.x + 0.68, 0.565, p.z + 0.48);

      const wf = this._zoneWireframes.get('agv_deck');
      if (wf) {
        wf.position.set(p.x, 0.565 / 2, p.z);
      }
    }
  }

  _initVisualHelpers() {
    this._visualGroup = new THREE.Group();
    this._visualGroup.name = 'IndustrialSafetyZonesAndImpact';

    // 1. Wireframe boxes for obstacles
    for (const obs of this.obstacles) {
      const size = new THREE.Vector3();
      const center = new THREE.Vector3();
      obs.box.getSize(size);
      obs.box.getCenter(center);

      const boxGeo = new THREE.BoxGeometry(size.x, size.y, size.z);
      const edgesGeo = new THREE.EdgesGeometry(boxGeo);
      boxGeo.dispose();

      const baseColor = obs.category === 'conveyor' || obs.category === 'rail'
        ? 0x06b6d4
        : (obs.category === 'pedestal' ? 0xf59e0b : 0x64748b);

      const mat = new THREE.LineBasicMaterial({
        color: baseColor,
        transparent: true,
        opacity: 0.38,
        depthTest: true
      });
      const wire = new THREE.LineSegments(edgesGeo, mat);
      wire.position.copy(center);
      wire.visible = false;
      wire.userData = { baseColor };
      this._visualGroup.add(wire);
      this._zoneWireframes.set(obs.id, wire);
    }

    // 2. Pulsing Impact Point Marker (Sphere + Ring)
    this._impactGroup = new THREE.Group();
    this._impactGroup.visible = false;

    const sphGeo = new THREE.SphereGeometry(0.045, 16, 16);
    const sphMat = new THREE.MeshBasicMaterial({
      color: 0xef4444,
      transparent: true,
      opacity: 0.92,
      depthTest: false
    });
    this._impactSphere = new THREE.Mesh(sphGeo, sphMat);
    this._impactSphere.renderOrder = 1020;

    const ringGeo = new THREE.TorusGeometry(0.095, 0.008, 10, 28);
    const ringMat = new THREE.MeshBasicMaterial({
      color: 0xfacc15,
      transparent: true,
      opacity: 0.95,
      depthTest: false
    });
    this._impactRing = new THREE.Mesh(ringGeo, ringMat);
    this._impactRing.rotation.x = Math.PI / 2;
    this._impactRing.renderOrder = 1021;

    this._impactGroup.add(this._impactSphere, this._impactRing);
    this._visualGroup.add(this._impactGroup);

    this.scene.add(this._visualGroup);
  }

  /**
   * Computes world-space multi-body collision primitives (Spheres & Capsules) for a robot
   */
  getRobotCollisionPrimitives(robotKey) {
    const prims = [];

    if (robotKey === 'arm6dof' && this.app?.arm6DOF) {
      const arm = this.app.arm6DOF;
      arm.root.updateMatrixWorld(true);

      // 0. J1 Turret & Shoulder Housing (self-collision only)
      if (arm.j1Group) {
        const tA = new THREE.Vector3(0, 0.05, 0).applyMatrix4(arm.j1Group.matrixWorld);
        const tB = new THREE.Vector3(0.03, 0.34, 0).applyMatrix4(arm.j1Group.matrixWorld);
        prims.push({ type: 'capsule', name: 'Thân xoay vai J1 (Arm)', linkGroup: 'turret', a: tA, b: tB, radius: 0.18, isUpperLink: false, selfOnly: true });
      }

      // 1. EOAT Suction Cup Face (4 corner spheres + plenum sphere)
      if (arm.gripperGroup) {
        const corners = [
          [0.153, -0.082, -0.062],
          [0.153,  0.082, -0.062],
          [0.153, -0.082,  0.062],
          [0.153,  0.082,  0.062]
        ];
        corners.forEach(([lx, ly, lz], idx) => {
          const wp = new THREE.Vector3(lx, ly, lz).applyMatrix4(arm.gripperGroup.matrixWorld);
          prims.push({ type: 'sphere', name: `Giác hút TCP #${idx + 1}`, linkGroup: 'eoat', center: wp, radius: 0.015, isUpperLink: true });
        });

        const plenumCenter = new THREE.Vector3(0.068, 0, 0).applyMatrix4(arm.gripperGroup.matrixWorld);
        prims.push({ type: 'sphere', name: 'Thân đầu hút EOAT', linkGroup: 'eoat', center: plenumCenter, radius: 0.070, isUpperLink: true });
      }

      // 2. Spherical Wrist J5
      if (arm.j5Group) {
        const p5 = new THREE.Vector3().setFromMatrixPosition(arm.j5Group.matrixWorld);
        prims.push({ type: 'sphere', name: 'Cổ tay cầu (J5)', linkGroup: 'wrist', center: p5, radius: 0.075, isUpperLink: true });
      }

      // 3. Forearm Capsule (env + self-collision proxies)
      if (arm.j3Group && arm.j5Group) {
        const p3 = new THREE.Vector3().setFromMatrixPosition(arm.j3Group.matrixWorld);
        const p5 = new THREE.Vector3().setFromMatrixPosition(arm.j5Group.matrixWorld);
        prims.push({ type: 'capsule', name: 'Cánh tay trên (J3-J5)', linkGroup: 'forearm', a: p3.clone().lerp(p5, 0.22), b: p5, radius: 0.074, isUpperLink: true });
        prims.push({ type: 'capsule', name: 'Cánh tay trên (J3-J5)', linkGroup: 'forearm_self', a: p3.clone().lerp(p5, 0.35), b: p5.clone(), radius: 0.070, isUpperLink: true, selfOnly: true });
        prims.push({ type: 'capsule', name: 'Cánh tay trên (J3-J5)', linkGroup: 'forearm_eoat', a: p3.clone().lerp(p5, 0.05), b: p3.clone().lerp(p5, 0.72), radius: 0.068, isUpperLink: true, selfOnly: true });
      }

      // 4. Lower Arm Capsule (env + self-collision proxy)
      if (arm.j2Group && arm.j3Group) {
        const p2 = new THREE.Vector3().setFromMatrixPosition(arm.j2Group.matrixWorld);
        const p3 = new THREE.Vector3().setFromMatrixPosition(arm.j3Group.matrixWorld);
        prims.push({ type: 'capsule', name: 'Cánh tay dưới (J2-J3)', linkGroup: 'lower', a: p2.clone().lerp(p3, 0.30), b: p3, radius: 0.078, isUpperLink: false });
        prims.push({ type: 'capsule', name: 'Cánh tay dưới (J2-J3)', linkGroup: 'lower_self', a: p2.clone().lerp(p3, 0.08), b: p2.clone().lerp(p3, 0.70), radius: 0.072, isUpperLink: false, selfOnly: true });
      }
    } else if (robotKey === 'palletizer' && this.app?.heavyPalletizer) {
      const pal = this.app.heavyPalletizer;
      pal.root.updateMatrixWorld(true);

      // 0. J1 Turret & Shoulder Housing (self-collision only)
      if (pal.j1Group) {
        const tA = new THREE.Vector3(0, 0.02, 0).applyMatrix4(pal.j1Group.matrixWorld);
        const tB = new THREE.Vector3(0.06, 0.28, 0).applyMatrix4(pal.j1Group.matrixWorld);
        prims.push({ type: 'capsule', name: 'Thân xoay vai J1 (Palletizer)', linkGroup: 'turret', a: tA, b: tB, radius: 0.24, isUpperLink: false, selfOnly: true });
      }

      // 1. Heavy Box Clamp & Vacuum EOAT
      if (pal.gripperAssembly) {
        const corners = [
          [-0.145, -0.122, -0.095],
          [ 0.145, -0.122, -0.095],
          [-0.145, -0.122,  0.095],
          [ 0.145, -0.122,  0.095]
        ];
        corners.forEach(([lx, ly, lz], idx) => {
          const wp = new THREE.Vector3(lx, ly, lz).applyMatrix4(pal.gripperAssembly.matrixWorld);
          prims.push({ type: 'sphere', name: `Đầu kẹp Palletizer #${idx + 1}`, linkGroup: 'eoat', center: wp, radius: 0.022, isUpperLink: true });
        });

        const hFrameCenter = new THREE.Vector3(0, -0.03, 0).applyMatrix4(pal.gripperAssembly.matrixWorld);
        prims.push({ type: 'sphere', name: 'Khung chữ H đầu gắp', linkGroup: 'eoat', center: hFrameCenter, radius: 0.095, isUpperLink: true });

        const clampLeft = new THREE.Vector3(-0.185, -0.17, 0).applyMatrix4(pal.gripperAssembly.matrixWorld);
        const clampRight = new THREE.Vector3(0.185, -0.17, 0).applyMatrix4(pal.gripperAssembly.matrixWorld);
        prims.push({ type: 'sphere', name: 'Má kẹp khí nén Palletizer', linkGroup: 'eoat', center: clampLeft, radius: 0.028, isUpperLink: true, selfOnly: true });
        prims.push({ type: 'sphere', name: 'Má kẹp khí nén Palletizer', linkGroup: 'eoat', center: clampRight, radius: 0.028, isUpperLink: true, selfOnly: true });
      }

      // 2. Wrist J5 & Elbow Counterweight Tail
      if (pal.j5Group) {
        const p5 = new THREE.Vector3().setFromMatrixPosition(pal.j5Group.matrixWorld);
        prims.push({ type: 'sphere', name: 'Cổ tay J5 (Palletizer)', linkGroup: 'wrist', center: p5, radius: 0.092, isUpperLink: true });
      }
      if (pal.j3Group) {
        const tail = new THREE.Vector3(-0.20, 0.04, 0).applyMatrix4(pal.j3Group.matrixWorld);
        prims.push({ type: 'sphere', name: 'Đuôi khuỷu tay J3 (Palletizer)', linkGroup: 'elbow_tail', center: tail, radius: 0.095, isUpperLink: true, selfOnly: true });
      }

      // 3. Forearm Capsule (env + self-collision proxies)
      if (pal.j3Group && pal.j5Group) {
        const p3 = new THREE.Vector3().setFromMatrixPosition(pal.j3Group.matrixWorld);
        const p5 = new THREE.Vector3().setFromMatrixPosition(pal.j5Group.matrixWorld);
        prims.push({ type: 'capsule', name: 'Cánh tay trên Palletizer', linkGroup: 'forearm', a: p3.clone().lerp(p5, 0.22), b: p5, radius: 0.092, isUpperLink: true });
        prims.push({ type: 'capsule', name: 'Cánh tay trên Palletizer (J3-J5)', linkGroup: 'forearm_self', a: p3.clone().lerp(p5, 0.35), b: p5.clone(), radius: 0.092, isUpperLink: true, selfOnly: true });
        prims.push({ type: 'capsule', name: 'Cánh tay trên Palletizer (J3-J5)', linkGroup: 'forearm_eoat', a: p3.clone().lerp(p5, 0.05), b: p3.clone().lerp(p5, 0.78), radius: 0.088, isUpperLink: true, selfOnly: true });
      }

      // 4. Lower Arm Capsule (env + self-collision proxy)
      if (pal.j2Group && pal.j3Group) {
        const p2 = new THREE.Vector3().setFromMatrixPosition(pal.j2Group.matrixWorld);
        const p3 = new THREE.Vector3().setFromMatrixPosition(pal.j3Group.matrixWorld);
        prims.push({ type: 'capsule', name: 'Cánh tay dưới Palletizer', linkGroup: 'lower', a: p2.clone().lerp(p3, 0.32), b: p3, radius: 0.102, isUpperLink: false });
        prims.push({ type: 'capsule', name: 'Cánh tay dưới Palletizer (J2-J3)', linkGroup: 'lower_self', a: p2.clone().lerp(p3, 0.08), b: p2.clone().lerp(p3, 0.72), radius: 0.105, isUpperLink: false, selfOnly: true });
      }
    } else if (robotKey === 'delta' && this.app?.deltaRobot) {
      const delta = this.app.deltaRobot;
      delta.root.updateMatrixWorld(true);

      if (delta.toolFlange) {
        const tipCenter = new THREE.Vector3(0, -0.085, 0).applyMatrix4(delta.toolFlange.matrixWorld);
        prims.push({ type: 'sphere', name: 'Đầu hút chân không Delta', linkGroup: 'eoat', center: tipCenter, radius: 0.012, isUpperLink: true });
      }
      if (delta.platformGroup) {
        const platCenter = new THREE.Vector3().setFromMatrixPosition(delta.platformGroup.matrixWorld);
        prims.push({ type: 'sphere', name: 'Bàn gắp di động Delta', linkGroup: 'eoat', center: platCenter, radius: 0.052, isUpperLink: true });
      }
    }

    return prims;
  }

  /**
   * Exact Sphere vs AABB distance & penetration
   */
  _sphereVsBox(center, radius, box) {
    const min = box.min;
    const max = box.max;
    const cx = THREE.MathUtils.clamp(center.x, min.x, max.x);
    const cy = THREE.MathUtils.clamp(center.y, min.y, max.y);
    const cz = THREE.MathUtils.clamp(center.z, min.z, max.z);

    const dx = center.x - cx;
    const dy = center.y - cy;
    const dz = center.z - cz;
    const dist = Math.hypot(dx, dy, dz);

    if (dist > 1e-7) {
      if (dist >= radius) return null;
      return {
        penetration: radius - dist,
        contactPoint: new THREE.Vector3(cx, cy, cz)
      };
    }

    // Center is strictly inside the box: find nearest face
    const faces = [
      { d: center.x - min.x, p: new THREE.Vector3(min.x, center.y, center.z) },
      { d: max.x - center.x, p: new THREE.Vector3(max.x, center.y, center.z) },
      { d: center.y - min.y, p: new THREE.Vector3(center.x, min.y, center.z) },
      { d: max.y - center.y, p: new THREE.Vector3(center.x, max.y, center.z) },
      { d: center.z - min.z, p: new THREE.Vector3(center.x, center.y, min.z) },
      { d: max.z - center.z, p: new THREE.Vector3(center.x, center.y, max.z) }
    ];
    let best = faces[0];
    for (let i = 1; i < faces.length; i++) {
      if (faces[i].d < best.d) best = faces[i];
    }
    return {
      penetration: radius + best.d,
      contactPoint: best.p
    };
  }

  /**
   * High-precision Capsule vs AABB distance & deepest penetration
   */
  _capsuleVsBox(a, b, radius, box) {
    let bestHit = null;
    let bestT = 0;
    const N = 10;
    const pt = this._vTmp1;

    for (let i = 0; i <= N; i++) {
      const t = i / N;
      pt.lerpVectors(a, b, t);
      const h = this._sphereVsBox(pt, radius, box);
      if (h && (!bestHit || h.penetration > bestHit.penetration)) {
        bestHit = h;
        bestT = t;
      }
    }

    if (!bestHit) return null;

    // Local 2-pass refinement around bestT
    let span = 1 / N;
    for (let pass = 0; pass < 2; pass++) {
      const lo = Math.max(0, bestT - span);
      const hi = Math.min(1, bestT + span);
      for (let k = 0; k <= 4; k++) {
        const t = lo + (hi - lo) * (k / 4);
        pt.lerpVectors(a, b, t);
        const h = this._sphereVsBox(pt, radius, box);
        if (h && h.penetration > bestHit.penetration) {
          bestHit = h;
          bestT = t;
        }
      }
      span *= 0.25;
    }

    return bestHit;
  }

  /**
   * Closest distance between two 3D segments (for robot-to-robot mutual collision)
   */
  _closestPtSegmentToSegment(p1, q1, p2, q2) {
    const d1 = new THREE.Vector3().subVectors(q1, p1);
    const d2 = new THREE.Vector3().subVectors(q2, p2);
    const r = new THREE.Vector3().subVectors(p1, p2);
    const a = d1.dot(d1);
    const e = d2.dot(d2);
    const f = d2.dot(r);

    let s = 0, t = 0;
    if (a <= 1e-8 && e <= 1e-8) {
      return { c1: p1.clone(), c2: p2.clone(), dist: p1.distanceTo(p2) };
    }
    if (a <= 1e-8) {
      t = THREE.MathUtils.clamp(f / e, 0, 1);
    } else {
      const c = d1.dot(r);
      if (e <= 1e-8) {
        s = THREE.MathUtils.clamp(-c / a, 0, 1);
      } else {
        const b = d1.dot(d2);
        const denom = a * e - b * b;
        s = denom !== 0 ? THREE.MathUtils.clamp((b * f - c * e) / denom, 0, 1) : 0;
        t = (b * s + f) / e;
        if (t < 0) {
          t = 0;
          s = THREE.MathUtils.clamp(-c / a, 0, 1);
        } else if (t > 1) {
          t = 1;
          s = THREE.MathUtils.clamp((b - c) / a, 0, 1);
        }
      }
    }

    const c1 = p1.clone().addScaledVector(d1, s);
    const c2 = p2.clone().addScaledVector(d2, t);
    return { c1, c2, dist: c1.distanceTo(c2) };
  }

  _primVsPrim(pA, pB) {
    const a1 = pA.type === 'sphere' ? pA.center : pA.a;
    const b1 = pA.type === 'sphere' ? pA.center : pA.b;
    const a2 = pB.type === 'sphere' ? pB.center : pB.a;
    const b2 = pB.type === 'sphere' ? pB.center : pB.b;
    const { c1, c2, dist } = this._closestPtSegmentToSegment(a1, b1, a2, b2);
    const rSum = pA.radius + pB.radius;
    if (dist >= rSum) return null;
    return {
      penetration: rSum - dist,
      contactPoint: c1.clone().lerp(c2, 0.5)
    };
  }

  /**
   * Evaluates all collision hazards for the given robot ('arm6dof' | 'palletizer' | 'delta')
   */
  evaluateRobot(robotKey) {
    if (!this.enabled) {
      return { colliding: false, maxPenetration: 0, linkName: '', obstacleId: '', obstacleName: '', contactPoint: null, allHits: [] };
    }

    this.updateDynamicObstacles();
    const prims = this.getRobotCollisionPrimitives(robotKey);
    const hits = [];

    // 1. Check against static & dynamic environment obstacles
    for (const obs of this.obstacles) {
      if (obs.robots && !obs.robots.includes(robotKey)) continue;

      for (const prim of prims) {
        if (prim.selfOnly) continue;
        if (obs.selfRobot === robotKey && !prim.isUpperLink) continue;

        const res = prim.type === 'sphere'
          ? this._sphereVsBox(prim.center, prim.radius, obs.box)
          : this._capsuleVsBox(prim.a, prim.b, prim.radius, obs.box);

        if (res && res.penetration > 0.0005) {
          hits.push({
            penetration: res.penetration,
            contactPoint: res.contactPoint,
            linkName: prim.name,
            obstacleId: obs.id,
            obstacleName: obs.selfRobot === robotKey ? `${obs.name} (Tự va chạm)` : obs.name
          });
        }
      }
    }

    // 2. Check Robot-to-Robot mutual interference
    const otherRobots = ['arm6dof', 'palletizer', 'delta'].filter(k => k !== robotKey);
    for (const otherKey of otherRobots) {
      const otherPrims = this.getRobotCollisionPrimitives(otherKey);
      if (otherPrims.length === 0) continue;
      const otherLabel = otherKey === 'arm6dof' ? 'Robot Arm 6-DOF' : (otherKey === 'palletizer' ? 'Robot Palletizer' : 'Robot Delta');

      for (const pA of prims) {
        if (pA.selfOnly) continue;
        for (const pB of otherPrims) {
          if (pB.selfOnly) continue;
          const res = this._primVsPrim(pA, pB);
          if (res && res.penetration > 0.001) {
            hits.push({
              penetration: res.penetration,
              contactPoint: res.contactPoint,
              linkName: pA.name,
              obstacleId: `robot_${otherKey}`,
              obstacleName: `Va chạm ${otherLabel} (${pB.name})`
            });
          }
        }
      }
    }

    // 3. Same-Robot Multi-Link Self-Collision Matrix
    const SELF_PAIR_MATRIX = [
      ['eoat', 'turret'],
      ['eoat', 'lower_self'],
      ['eoat', 'forearm_eoat'],
      ['wrist', 'turret'],
      ['wrist', 'lower_self'],
      ['forearm_self', 'turret'],
      ['forearm_self', 'lower_self'],
      ['elbow_tail', 'turret']
    ];

    for (const [groupA, groupB] of SELF_PAIR_MATRIX) {
      for (const pA of prims) {
        if (pA.linkGroup !== groupA) continue;
        for (const pB of prims) {
          if (pB.linkGroup !== groupB) continue;
          const res = this._primVsPrim(pA, pB);
          if (res && res.penetration > 0.001) {
            hits.push({
              penetration: res.penetration,
              contactPoint: res.contactPoint,
              linkName: pA.name,
              obstacleId: `self_collision_${robotKey}`,
              obstacleName: `Tự va chạm thân Robot (${pB.name})`
            });
          }
        }
      }
    }

    if (hits.length === 0) {
      return { colliding: false, maxPenetration: 0, linkName: '', obstacleId: '', obstacleName: '', contactPoint: null, allHits: [] };
    }

    hits.sort((a, b) => b.penetration - a.penetration);
    const worst = hits[0];
    return {
      colliding: true,
      maxPenetration: worst.penetration,
      linkName: worst.linkName,
      obstacleId: worst.obstacleId,
      obstacleName: worst.obstacleName,
      contactPoint: worst.contactPoint,
      allHits: hits
    };
  }

  /**
   * Core Motion Guard for Teach/Jog & Sliders:
   * - In FSU_GUARD: prevents penetrating moves, binary-clamps right to surface boundary, allows retracting away
   * - In SHOCK_LOCK: halts on collision, latches ALM-4315 alarm, drops servo until [RESET VA CHẠM]
   */
  guardMove(robotKey, applyCandidateFn, restorePrevFn, interpolateFn = null) {
    if (!this.enabled) {
      const ok = applyCandidateFn();
      return { allowed: ok !== false, hit: null };
    }

    // Check SHOCK_LOCK latched alarm
    if (this.mode === 'SHOCK_LOCK' && this.latchedAlarms[robotKey]) {
      const latchedHit = this.latchedAlarms[robotKey];
      return {
        allowed: false,
        latched: true,
        hit: latchedHit,
        message: `⛔ [ALM-4315 SHOCK LOCK] Đã khóa va chạm (${latchedHit.linkName} ↔ ${latchedHit.obstacleName}). Bấm [RESET VA CHẠM] để lùi an toàn!`
      };
    }

    const prevHit = this.evaluateRobot(robotKey);
    const candResult = applyCandidateFn();
    if (candResult === false) {
      return { allowed: false, hit: null };
    }

    const nextHit = this.evaluateRobot(robotKey);

    // 1. Safe non-colliding pose
    if (!nextHit.colliding) {
      this._clearTransientImpact(robotKey);
      return { allowed: true, hit: null };
    }

    // 2. Retract Escape: already in contact, and this step strictly reduces penetration
    if (prevHit.colliding && nextHit.maxPenetration < prevHit.maxPenetration - 1e-5) {
      this.triggerVisualImpact(nextHit, false);
      return {
        allowed: true,
        escaping: true,
        hit: nextHit,
        message: `↩️ Đang rút lùi thoát vùng va chạm [${nextHit.obstacleName}]...`
      };
    }

    // 3. Collision detected! Clamp right to boundary (if previously clear & interpolator available) or restore
    let clamped = false;
    if (!prevHit.colliding && typeof interpolateFn === 'function') {
      let lo = 0.0;
      let hi = 1.0;
      for (let i = 0; i < 4; i++) {
        const mid = 0.5 * (lo + hi);
        interpolateFn(mid);
        const hMid = this.evaluateRobot(robotKey);
        if (hMid.colliding) {
          hi = mid;
        } else {
          lo = mid;
        }
      }
      if (lo > 0.02) {
        interpolateFn(lo);
        clamped = true;
      } else {
        restorePrevFn();
      }
    } else {
      restorePrevFn();
    }

    this.triggerVisualImpact(nextHit, this.mode === 'SHOCK_LOCK');
    this.playCollisionSound(nextHit.contactPoint);

    const msgPrefix = this.mode === 'SHOCK_LOCK' ? '🚨 [ALM-4315 SHOCK LOCK]' : '🛡️ [FSU CHẶN VA CHẠM]';
    const message = `${msgPrefix} ${nextHit.linkName} chạm ${nextHit.obstacleName}! (${this.mode === 'SHOCK_LOCK' ? 'Đã ngắt Servo — bấm RESET VA CHẠM' : 'Đã giữ dừng an toàn, hãy Jog lùi ra'})`;

    if (this.mode === 'SHOCK_LOCK') {
      this.latchedAlarms[robotKey] = nextHit;
      if (this.app?.vipaHMI) {
        this.app.vipaHMI.addAlarm('ALM-4315', 'EMERGENCY', message);
      }
      this.app?.syncCollisionUI?.();
      return { allowed: false, latched: true, clamped, hit: nextHit, message };
    }

    this.app?.syncCollisionUI?.(robotKey, nextHit);
    return { allowed: false, latched: false, clamped, hit: nextHit, message };
  }

  resetAlarm(robotKey = null) {
    if (robotKey) {
      this.latchedAlarms[robotKey] = null;
    } else {
      this.latchedAlarms.arm6dof = null;
      this.latchedAlarms.palletizer = null;
      this.latchedAlarms.delta = null;
    }

    this._clearTransientImpact();
    this.app?.syncCollisionUI?.();
    this.app?.markSceneDirty?.();
  }

  setMode(mode) {
    if (mode !== 'FSU_GUARD' && mode !== 'SHOCK_LOCK') return;
    this.mode = mode;
    if (mode === 'FSU_GUARD') {
      this.resetAlarm();
    }
    this.app?.syncCollisionUI?.();
  }

  setSafetyZonesVisible(visible) {
    this.showSafetyZones = Boolean(visible);
    for (const [id, wire] of this._zoneWireframes.entries()) {
      const isHit = (this._activeHitObstacleId === id && this._highlightTimer > 0);
      wire.visible = this.showSafetyZones || isHit;
      if (!isHit) {
        wire.material.color.setHex(wire.userData.baseColor);
        wire.material.opacity = 0.35;
      }
    }
    this.app?.markSceneDirty?.();
    this.app?.syncCollisionUI?.();
  }

  triggerVisualImpact(hit, persistent = false) {
    if (!this.scene || !this._impactGroup || !hit || !hit.contactPoint) return;

    this._impactGroup.position.copy(hit.contactPoint);
    this._impactGroup.visible = true;
    this._highlightTimer = persistent ? 9999 : 1.6;

    // Reset previous highlighted obstacle
    if (this._activeHitObstacleId && this._activeHitObstacleId !== hit.obstacleId) {
      const prevWire = this._zoneWireframes.get(this._activeHitObstacleId);
      if (prevWire) {
        prevWire.material.color.setHex(prevWire.userData.baseColor);
        prevWire.material.opacity = 0.35;
        prevWire.visible = this.showSafetyZones;
      }
    }

    this._activeHitObstacleId = hit.obstacleId;
    const wire = this._zoneWireframes.get(hit.obstacleId);
    if (wire) {
      wire.material.color.setHex(0xef4444);
      wire.material.opacity = 0.92;
      wire.visible = true;
    }

    this.app?.markSceneDirty?.();
  }

  _clearTransientImpact() {
    const hasLatched = Boolean(this.latchedAlarms.arm6dof || this.latchedAlarms.palletizer || this.latchedAlarms.delta);
    if (hasLatched) return;

    if (this._impactGroup) this._impactGroup.visible = false;
    if (this._activeHitObstacleId) {
      const wire = this._zoneWireframes.get(this._activeHitObstacleId);
      if (wire) {
        wire.material.color.setHex(wire.userData.baseColor);
        wire.material.opacity = 0.35;
        wire.visible = this.showSafetyZones;
      }
      this._activeHitObstacleId = null;
    }
    this._highlightTimer = 0;
  }

  hasActiveVisual() {
    return Boolean(this._impactGroup && this._impactGroup.visible);
  }

  updateVisuals(dt = 0.016) {
    if (!this._impactGroup || !this._impactGroup.visible) return;

    const hasLatched = Boolean(this.latchedAlarms.arm6dof || this.latchedAlarms.palletizer || this.latchedAlarms.delta);
    if (!hasLatched) {
      this._highlightTimer -= dt;
      if (this._highlightTimer <= 0) {
        this._clearTransientImpact();
        this.app?.syncCollisionUI?.();
        this.app?.markSceneDirty?.();
        return;
      }
    }

    const pulse = 1.0 + 0.25 * Math.sin(performance.now() * 0.014);
    this._impactSphere.scale.setScalar(pulse);
    this._impactRing.scale.setScalar(1.15 + 0.35 * Math.abs(Math.sin(performance.now() * 0.01)));
  }

  playCollisionSound(worldPos) {
    const now = performance.now();
    if (now - this._lastSoundTime < 450) return;
    this._lastSoundTime = now;

    if (this.app?.soundEngine) {
      if (typeof this.app.soundEngine.playScannerBeep === 'function') {
        this.app.soundEngine.playScannerBeep(false, worldPos);
      }
      if (this.mode === 'SHOCK_LOCK' && typeof this.app.soundEngine.playServoBrake === 'function') {
        this.app.soundEngine.playServoBrake(true, worldPos);
      }
    }
  }
}
