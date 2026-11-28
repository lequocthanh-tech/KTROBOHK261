import * as THREE from 'three';
import {
  computeSerialGeometricJacobian,
  getSerial6DOFDescriptor
} from './CoordinateFrameEngine.js?v=1.1';

/**
 * SingularityEngine.js
 *
 * Industrial Robot Singularity Simulation & 3D Map Visualizer
 * Supports Yaskawa GP12 (arm6dof), KUKA KR210 (palletizer), and FANUC Delta (delta):
 * - Real-time 6x6 / 3x3 Jacobian determinant evaluation (det(J) -> 0)
 * - 3 serial singularities: Wrist (J5 -> 0°), Shoulder (r_W -> 0), Elbow (full extension)
 * - Delta outer workspace boundary singularity (R -> 250 mm)
 * - Realistic Jerk & Servo Overload Fault simulation (ALM-4410) in Cartesian modes,
 *   while JOINT mode stays 100% immune (never inverts J)
 * - Live 3D visualization of all singularities around each robot + 1-click guided presets
 */

export const SINGULARITY_TEST_PRESETS = {
  arm6dof: {
    WRIST: {
      angles: { s: -75, l: -16, u: -28, r: 0, b: -5, t: 0 },
      coord: 'WORLD',
      title: 'Kỳ dị Cổ tay (Wrist J5→0°)',
      guide: 'Đang đứng sát Kỳ dị Cổ tay (khớp B = -5°, trục R & T sắp thẳng hàng). Trên bảng Teach (hệ WORLD), nhấn giữ [Yw-] hoặc [Ry+] để đi qua B=0° — quan sát cổ tay giật xoay & quá tải ALARM 4410. Đổi sang [JOINT] bấm [B+] sẽ đi qua êm 100%.'
    },
    SHOULDER: {
      angles: { s: -75, l: 56, u: -20, r: 0, b: -45, t: 0 },
      coord: 'WORLD',
      title: 'Kỳ dị Vai (Shoulder r→0)',
      guide: 'Đang đứng sát Trụ Đỏ Kỳ dị Vai (trên đỉnh trục S/J1). Hãy giữ [Zw-] ở hệ WORLD để kéo đầu gắp cắt ngang trục đỏ — quan sát đế S(J1) giật xoay mạnh!'
    },
    ELBOW: {
      angles: { s: -75, l: -18, u: 65, r: 0, b: -45, t: 0 },
      coord: 'WORLD',
      title: 'Kỳ dị Khuỷu tay (Elbow Duỗi thẳng)',
      guide: 'Đang đứng sát Vỏ Cầu Vàng Kỳ dị Khuỷu tay (gần duỗi thẳng 100%). Hãy giữ [Yw+] ở hệ WORLD chạm vỏ cầu để thấy det(J) → 0 và khớp L/U rung giật quá tải!'
    }
  },
  palletizer: {
    WRIST: {
      angles: { j1: 0, j2: -10, j3: -10, j4: 0, j5: -5, j6: 0 },
      coord: 'WORLD',
      title: 'Kỳ dị Cổ tay KR210 (J5→0°)',
      guide: 'Đang đứng sát Kỳ dị Cổ tay KR210 (J5 = -5°). Giữ [Yw-] hoặc [Ry+] ở hệ WORLD để đi qua J5=0° và xem trục J4 & J6 xoắn giật cực mạnh!'
    },
    SHOULDER: {
      angles: { j1: 0, j2: 64, j3: -25, j4: 0, j5: -45, j6: 0 },
      coord: 'WORLD',
      title: 'Kỳ dị Vai KR210 (Đỉnh J1)',
      guide: 'Đang đứng sát Trụ Đỏ Kỳ dị Vai KR210. Giữ [Xw-] ở hệ WORLD đưa đầu gắp xuyên trục đỏ thẳng đứng để thấy đế J1 giật xoay!'
    },
    ELBOW: {
      angles: { j1: 0, j2: -12, j3: 76, j4: 0, j5: -45, j6: 0 },
      coord: 'WORLD',
      title: 'Kỳ dị Khuỷu KR210 (Duỗi thẳng)',
      guide: 'Đang đứng sát Vỏ Cầu Vàng Kỳ dị Khuỷu KR210 (gần duỗi thẳng 100%). Giữ [Yw+] ở hệ WORLD tiến sát vỏ cầu để thấy det(J) → 0 và quá tải!'
    }
  },
  delta: {
    BOUNDARY: {
      pos: { x: 225, y: 0, z: -385, yaw: 0 },
      coord: 'BASE',
      title: 'Biên Kỳ dị Delta (R→250mm)',
      guide: 'Đang đứng sát vỏ trụ Kỳ dị Delta (R = 225/250mm). Giữ [X+] ở hệ BASE/WORLD để tiến sát biên kỳ dị và quan sát det(J) suy giảm!'
    }
  }
};

function det3x3(m) {
  return (
    m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) -
    m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0]) +
    m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0])
  );
}

/**
 * Evaluates live Jacobian singularity metrics for a 6-DOF serial robot
 */
export function analyzeSerialSingularity(robot) {
  const jac = computeSerialGeometricJacobian(robot);
  if (!jac) return null;

  const { detJ, absDetJ, pWrist, pElbow, pBase, pTcp, desc } = jac;
  const keys = desc.keys;
  const isArm = desc.type === 'arm6dof';
  const normRef = isArm ? 0.48 : 0.60;
  const manip = THREE.MathUtils.clamp(absDetJ / normRef, 0, 1);

  const wristAngleDeg = Math.abs(robot.angles[keys[4]] || 0);
  const wristRisk = THREE.MathUtils.clamp(100 * (1 - wristAngleDeg / 18), 0, 100);

  const shoulderRadiusM = Math.hypot(pWrist.x - pBase.x, pWrist.z - pBase.z);
  const shoulderRisk = THREE.MathUtils.clamp(100 * (1 - shoulderRadiusM / 0.24), 0, 100);

  const elbowStretchTargetDeg = isArm ? 72.65 : 84.615;
  const elbowStretchDeg = Math.abs((robot.angles[keys[2]] || 0) - elbowStretchTargetDeg);
  const elbowRisk = THREE.MathUtils.clamp(100 * (1 - elbowStretchDeg / 22), 0, 100);

  const maxRisk = Math.max(wristRisk, shoulderRisk, elbowRisk);
  let dominantType = 'NONE';
  let affectedJoints = [];
  if (maxRisk >= 25) {
    if (wristRisk >= shoulderRisk && wristRisk >= elbowRisk) {
      dominantType = 'WRIST';
      affectedJoints = isArm ? ['R', 'T', 'B'] : ['J4', 'J6', 'J5'];
    } else if (shoulderRisk >= elbowRisk) {
      dominantType = 'SHOULDER';
      affectedJoints = isArm ? ['S'] : ['J1'];
    } else {
      dominantType = 'ELBOW';
      affectedJoints = isArm ? ['L', 'U'] : ['J2', 'J3'];
    }
  }

  let severity = 'SAFE';
  if (absDetJ < 0.008 || maxRisk >= 90) severity = 'SINGULAR';
  else if (absDetJ < 0.028 || maxRisk >= 72) severity = 'CRITICAL';
  else if (absDetJ < 0.065 || maxRisk >= 45) severity = 'WARNING';

  return {
    robotKey: isArm ? 'arm6dof' : 'palletizer',
    detJ,
    absDetJ,
    manipulability: manip,
    wristAngleDeg,
    wristRisk,
    shoulderRadiusM,
    shoulderRisk,
    elbowStretchDeg,
    elbowRisk,
    maxRisk,
    dominantType,
    affectedJoints,
    severity,
    pWrist,
    pElbow,
    pBase,
    pTcp
  };
}

/**
 * Evaluates numerical 3x3 Jacobian determinant & outer-radius singularity proximity for Delta Robot
 */
export function analyzeDeltaSingularity(deltaRobot, deltaKin) {
  if (!deltaRobot || !deltaKin) return null;

  const degAngles = deltaRobot.getJointAngles
    ? deltaRobot.getJointAngles()
    : {
        m1: THREE.MathUtils.radToDeg(deltaRobot.theta?.[0] || 0),
        m2: THREE.MathUtils.radToDeg(deltaRobot.theta?.[1] || 0),
        m3: THREE.MathUtils.radToDeg(deltaRobot.theta?.[2] || 0)
      };

  const t = [degAngles.m1, degAngles.m2, degAngles.m3];
  const epsDeg = 0.05;
  const epsRad = THREE.MathUtils.degToRad(epsDeg);
  const J = [[0, 0, 0], [0, 0, 0], [0, 0, 0]];

  for (let col = 0; col < 3; col++) {
    const tp = [...t];
    const tm = [...t];
    tp[col] += epsDeg;
    tm[col] -= epsDeg;
    const fkp = deltaKin.forwardKinematics(tp[0], tp[1], tp[2]);
    const fkm = deltaKin.forwardKinematics(tm[0], tm[1], tm[2]);
    if (fkp.success && fkm.success) {
      // Convert mm -> m so numerical scale matches SI m/rad
      J[0][col] = ((fkp.x - fkm.x) * 0.001) / (2 * epsRad);
      J[1][col] = ((fkp.y - fkm.y) * 0.001) / (2 * epsRad);
      J[2][col] = ((fkp.z - fkm.z) * 0.001) / (2 * epsRad);
    }
  }

  const detJ = det3x3(J);
  const absDetJ = Math.abs(detJ);
  const cart = deltaRobot.getDeltaCartesian ? deltaRobot.getDeltaCartesian() : { x: 0, y: 0, z: -380 };
  const rMm = Math.hypot(cart.x, cart.y);
  const marginMm = Math.max(0, 250 - rMm);
  const risk = THREE.MathUtils.clamp(100 * (1 - marginMm / 45), 0, 100);
  const manip = THREE.MathUtils.clamp(absDetJ / 0.008, 0, 1);

  let severity = 'SAFE';
  if (marginMm <= 5 || absDetJ < 0.0005) severity = 'SINGULAR';
  else if (marginMm <= 18 || risk >= 72) severity = 'CRITICAL';
  else if (marginMm <= 38 || risk >= 45) severity = 'WARNING';

  return {
    robotKey: 'delta',
    detJ,
    absDetJ,
    manipulability: manip,
    rMm,
    marginMm,
    wristAngleDeg: 90,
    wristRisk: 0,
    shoulderRadiusM: 1,
    shoulderRisk: 0,
    elbowStretchDeg: marginMm,
    elbowRisk: risk,
    maxRisk: risk,
    dominantType: risk >= 30 ? 'ELBOW' : 'NONE',
    affectedJoints: risk >= 30 ? ['M1', 'M2', 'M3'] : [],
    severity,
    pTcp: deltaRobot.getEndEffectorWorldPosition ? deltaRobot.getEndEffectorWorldPosition() : new THREE.Vector3(1.2, 1.0, -0.1)
  };
}

export class SingularityEngine {
  constructor(app) {
    this.app = app;
    this.scene = app ? app.scene : null;

    this.mode = 'REALISTIC_JERK'; // 'REALISTIC_JERK' | 'DAMPED_SAFE'
    this.visible3D = false;
    this.visualFilter = 'ALL'; // 'ALL' | 'WRIST' | 'SHOULDER' | 'ELBOW' | 'BOUNDARY'
    this.selectedRobot = 'arm6dof'; // 'arm6dof' | 'palletizer' | 'delta'

    this.overloadLatched = {
      arm6dof: null,
      palletizer: null,
      delta: null
    };

    this.lastTelemetry = {
      arm6dof: null,
      palletizer: null,
      delta: null
    };

    this.lastJogFeedback = {
      arm6dof: null,
      palletizer: null,
      delta: null
    };

    this.activeGuideText = 'Chọn robot & bấm 1 điểm thử nghiệm bên trên để chuyển ngay sang Teach sát điểm kỳ dị det(J)=0.';
    this._jerkCounter = 0;
    this._pulseTime = 0;
    this._lastSoundTime = 0;
    this._overloadBeaconTimer = 0;
    this._activeVisualRobot = 'arm6dof';

    this._visualRoot = null;
    this._robotVisuals = {};
    this._overloadGroup = null;
    this._overloadRingA = null;
    this._overloadRingB = null;

    if (this.scene) {
      this._initVisualHelpers();
    }
  }

  nextJerkPhase() {
    this._jerkCounter = (this._jerkCounter + 1) % 2;
    return this._jerkCounter === 0 ? 1 : -1;
  }

  _createLabelSprite(text, colorHex = '#fca5a5', borderHex = '#ef4444') {
    if (typeof document === 'undefined') return new THREE.Object3D();
    const canvas = document.createElement('canvas');
    canvas.width = 360;
    canvas.height = 68;
    const ctx = canvas.getContext('2d');

    ctx.fillStyle = 'rgba(9, 13, 22, 0.90)';
    ctx.strokeStyle = borderHex;
    ctx.lineWidth = 3;
    ctx.beginPath();
    ctx.roundRect(4, 4, 352, 60, 12);
    ctx.fill();
    ctx.stroke();

    ctx.font = 'bold 22px "JetBrains Mono", Consolas, monospace';
    ctx.fillStyle = colorHex;
    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';
    ctx.fillText(text, 180, 34);

    const tex = new THREE.CanvasTexture(canvas);
    const mat = new THREE.SpriteMaterial({
      map: tex,
      transparent: true,
      depthTest: false
    });
    const sprite = new THREE.Sprite(mat);
    sprite.scale.set(0.56, 0.11, 1);
    sprite.renderOrder = 1015;
    return sprite;
  }

  _buildSerialVisualGroup(robotKey) {
    const isArm = robotKey === 'arm6dof';
    const base = isArm
      ? (this.app?.arm6DOF?.basePosition || new THREE.Vector3(-1.25, 0, -0.86))
      : (this.app?.heavyPalletizer?.basePosition || new THREE.Vector3(-4.50, 0, -0.65));
    const d1 = isArm ? 0.96 : 0.6515;
    const rMax = isArm ? 1.54 : 1.72;

    const group = new THREE.Group();
    group.name = `SingularityMap_${robotKey}`;
    group.visible = false;

    // 1. Shoulder Singularity Pillar (r_W -> 0 along J1 vertical axis)
    const shoulderGroup = new THREE.Group();
    const pillarGeo = new THREE.CylinderGeometry(0.065, 0.065, 1.55, 24, 1, true);
    const pillarMat = new THREE.MeshBasicMaterial({
      color: 0xef4444,
      transparent: true,
      opacity: 0.24,
      side: THREE.DoubleSide,
      depthWrite: false
    });
    const pillar = new THREE.Mesh(pillarGeo, pillarMat);
    pillar.position.set(base.x, d1 + 0.65, base.z);
    shoulderGroup.add(pillar);

    const shoulderRings = [];
    for (const ry of [d1 + 0.12, d1 + 0.65, d1 + 1.18]) {
      const ring = new THREE.Mesh(
        new THREE.TorusGeometry(0.11, 0.008, 8, 32),
        new THREE.MeshBasicMaterial({ color: 0xf87171, transparent: true, opacity: 0.85, depthWrite: false })
      );
      ring.rotation.x = Math.PI / 2;
      ring.position.set(base.x, ry, base.z);
      shoulderGroup.add(ring);
      shoulderRings.push(ring);
    }

    const shoulderLbl = this._createLabelSprite('⚠️ KỲ DỊ VAI (r=0)', '#fca5a5', '#ef4444');
    shoulderLbl.position.set(base.x, d1 + 1.52, base.z);
    shoulderGroup.add(shoulderLbl);
    group.add(shoulderGroup);

    // 2. Elbow Extension Boundary Hemisphere (Outer reach det(J) -> 0)
    const elbowGroup = new THREE.Group();
    const domeGeo = new THREE.SphereGeometry(rMax, 24, 14, 0, Math.PI * 2, 0.08, Math.PI * 0.44);
    const domeWireGeo = new THREE.WireframeGeometry(domeGeo);
    domeGeo.dispose();
    const domeWire = new THREE.LineSegments(
      domeWireGeo,
      new THREE.LineBasicMaterial({ color: 0xfacc15, transparent: true, opacity: 0.22, depthWrite: false })
    );
    domeWire.position.set(base.x, d1, base.z);
    elbowGroup.add(domeWire);

    const elbowEqRing = new THREE.Mesh(
      new THREE.TorusGeometry(rMax, 0.012, 8, 64),
      new THREE.MeshBasicMaterial({ color: 0xfbbf24, transparent: true, opacity: 0.55, depthWrite: false })
    );
    elbowEqRing.rotation.x = Math.PI / 2;
    elbowEqRing.position.set(base.x, d1 + 0.12, base.z);
    elbowGroup.add(elbowEqRing);

    const elbowLbl = this._createLabelSprite('⚠️ KỲ DỊ KHUỶU (DUỖI THẲNG)', '#fde047', '#f59e0b');
    elbowLbl.position.set(base.x + (isArm ? 0.55 : 0.72), d1 + rMax * 0.86, base.z);
    elbowGroup.add(elbowLbl);
    group.add(elbowGroup);

    // 3. Dynamic Live Wrist J5 Singularity Halo (follows J5 wrist in 3D)
    const wristGroup = new THREE.Group();
    const wristRingMat = new THREE.MeshBasicMaterial({
      color: 0xa855f7,
      transparent: true,
      opacity: 0.78,
      depthTest: false
    });
    const wristRing = new THREE.Mesh(new THREE.TorusGeometry(0.145, 0.008, 10, 32), wristRingMat);
    wristRing.renderOrder = 1012;
    wristGroup.add(wristRing);

    // J4 (Cyan) & J6 (Magenta) axis indicator beams converging at J5=0°
    const beamGeo = new THREE.CylinderGeometry(0.005, 0.005, 0.34, 8);
    const j4Beam = new THREE.Mesh(
      beamGeo,
      new THREE.MeshBasicMaterial({ color: 0x22d3ee, transparent: true, opacity: 0.85, depthTest: false })
    );
    j4Beam.renderOrder = 1013;
    const j6Beam = new THREE.Mesh(
      beamGeo,
      new THREE.MeshBasicMaterial({ color: 0xf43f5e, transparent: true, opacity: 0.85, depthTest: false })
    );
    j6Beam.renderOrder = 1013;
    wristGroup.add(j4Beam, j6Beam);

    const wristLbl = this._createLabelSprite('⚠️ KỲ DỊ CỔ TAY (J5=0°)', '#e9d5ff', '#a855f7');
    wristLbl.position.set(0, 0.24, 0);
    wristGroup.add(wristLbl);
    group.add(wristGroup);

    // 4. Floating Diamond Target Beacons at the 3 exact preset poses
    const presetBeacons = {};
    const presets = SINGULARITY_TEST_PRESETS[robotKey] || {};
    const beaconColors = { WRIST: 0xc084fc, SHOULDER: 0xf87171, ELBOW: 0xfacc15 };
    for (const pKey of ['WRIST', 'SHOULDER', 'ELBOW']) {
      const oct = new THREE.Mesh(
        new THREE.OctahedronGeometry(0.042, 0),
        new THREE.MeshBasicMaterial({
          color: beaconColors[pKey] || 0x38bdf8,
          transparent: true,
          opacity: 0.85,
          wireframe: true
        })
      );
      oct.visible = Boolean(presets[pKey]);
      group.add(oct);
      presetBeacons[pKey] = oct;
    }

    this._visualRoot.add(group);
    return {
      group,
      shoulderGroup,
      elbowGroup,
      shoulderRings,
      domeWire,
      elbowEqRing,
      wristGroup,
      wristRing,
      wristRingMat,
      j4Beam,
      j6Beam,
      presetBeacons
    };
  }

  _buildDeltaVisualGroup() {
    const base = this.app?.deltaRobot?.basePosition || new THREE.Vector3(1.2, 1.42, -0.1);
    const group = new THREE.Group();
    group.name = 'SingularityMap_delta';
    group.visible = false;

    const cylGeo = new THREE.CylinderGeometry(0.25, 0.25, 0.20, 40, 1, true);
    const cylMat = new THREE.MeshBasicMaterial({
      color: 0xf59e0b,
      transparent: true,
      opacity: 0.16,
      side: THREE.DoubleSide,
      depthWrite: false
    });
    const cyl = new THREE.Mesh(cylGeo, cylMat);
    cyl.position.set(base.x, 0.99, base.z);
    group.add(cyl);

    const rings = [];
    for (const ry of [0.895, 1.085]) {
      const ring = new THREE.Mesh(
        new THREE.TorusGeometry(0.25, 0.008, 8, 48),
        new THREE.MeshBasicMaterial({ color: 0xfbbf24, transparent: true, opacity: 0.85, depthWrite: false })
      );
      ring.rotation.x = Math.PI / 2;
      ring.position.set(base.x, ry, base.z);
      group.add(ring);
      rings.push(ring);
    }

    const lbl = this._createLabelSprite('⚠️ BIÊN KỲ DỊ DELTA (R=250mm)', '#fde047', '#f59e0b');
    lbl.position.set(base.x, 1.19, base.z);
    group.add(lbl);

    this._visualRoot.add(group);
    return { group, rings };
  }

  _initVisualHelpers() {
    this._visualRoot = new THREE.Group();
    this._visualRoot.name = 'IndustrialSingularityVisuals';

    this._robotVisuals.arm6dof = this._buildSerialVisualGroup('arm6dof');
    this._robotVisuals.palletizer = this._buildSerialVisualGroup('palletizer');
    this._robotVisuals.delta = this._buildDeltaVisualGroup();

    // Overload / Jerk Warning Pulse Beacon
    this._overloadGroup = new THREE.Group();
    this._overloadGroup.visible = false;

    const rMatA = new THREE.MeshBasicMaterial({ color: 0xef4444, transparent: true, opacity: 0.95, depthTest: false });
    const rMatB = new THREE.MeshBasicMaterial({ color: 0xfacc15, transparent: true, opacity: 0.95, depthTest: false });
    this._overloadRingA = new THREE.Mesh(new THREE.TorusGeometry(0.16, 0.012, 10, 32), rMatA);
    this._overloadRingB = new THREE.Mesh(new THREE.TorusGeometry(0.11, 0.010, 10, 32), rMatB);
    this._overloadRingA.rotation.x = Math.PI / 2;
    this._overloadRingA.renderOrder = 1025;
    this._overloadRingB.renderOrder = 1026;
    this._overloadGroup.add(this._overloadRingA, this._overloadRingB);
    this._visualRoot.add(this._overloadGroup);

    this.scene.add(this._visualRoot);
    this._computePresetBeaconPositions();
  }

  _computePresetBeaconPositions() {
    for (const robotKey of ['arm6dof', 'palletizer']) {
      const robot = robotKey === 'arm6dof' ? this.app?.arm6DOF : this.app?.heavyPalletizer;
      const vis = this._robotVisuals[robotKey];
      const presets = SINGULARITY_TEST_PRESETS[robotKey];
      if (!robot || !vis || !presets) continue;

      const orig = { ...robot.angles };
      const keys = Object.keys(orig);
      for (const pKey of ['WRIST', 'SHOULDER', 'ELBOW']) {
        const preset = presets[pKey];
        const beacon = vis.presetBeacons[pKey];
        if (!preset || !beacon) continue;
        const a = preset.angles;
        robot.setJointAngles(a[keys[0]], a[keys[1]], a[keys[2]], a[keys[3]], a[keys[4]], a[keys[5]]);
        robot.root.updateMatrixWorld(true);
        const pos = new THREE.Vector3();
        robot.tcpMarker?.getWorldPosition(pos);
        beacon.position.copy(pos);
      }
      robot.setJointAngles(orig[keys[0]], orig[keys[1]], orig[keys[2]], orig[keys[3]], orig[keys[4]], orig[keys[5]]);
    }
  }

  setMode(mode) {
    if (mode !== 'REALISTIC_JERK' && mode !== 'DAMPED_SAFE') return;
    this.mode = mode;
    if (mode === 'DAMPED_SAFE') {
      this.resetOverload();
    }
    this.app?.syncSingularityUI?.();
  }

  setSelectedRobot(robotKey) {
    if (!['arm6dof', 'palletizer', 'delta'].includes(robotKey)) return;
    this.selectedRobot = robotKey;
    if (this.visible3D) {
      this._refreshGroupVisibility();
    }
    this.evaluateRobot(robotKey);
    this.app?.syncSingularityUI?.();
  }

  setVisualsVisible(visible, robotKey = null, filter = 'ALL') {
    this.visible3D = Boolean(visible);
    this.visualFilter = filter || 'ALL';
    if (robotKey && ['arm6dof', 'palletizer', 'delta'].includes(robotKey)) {
      this.selectedRobot = robotKey;
    }
    this._refreshGroupVisibility();
    this.app?.markSceneDirty?.();
    this.app?.syncSingularityUI?.();
  }

  _refreshGroupVisibility() {
    const f = this.visualFilter || 'ALL';
    for (const k of ['arm6dof', 'palletizer', 'delta']) {
      const v = this._robotVisuals[k];
      if (!v || !v.group) continue;
      v.group.visible = this.visible3D && (this.selectedRobot === k);
      if (k === 'arm6dof' || k === 'palletizer') {
        if (v.shoulderGroup) v.shoulderGroup.visible = (f === 'ALL' || f === 'SHOULDER');
        if (v.elbowGroup) v.elbowGroup.visible = (f === 'ALL' || f === 'ELBOW');
        if (v.wristGroup) v.wristGroup.visible = (f === 'ALL' || f === 'WRIST');
        const presets = SINGULARITY_TEST_PRESETS[k] || {};
        for (const pKey of ['WRIST', 'SHOULDER', 'ELBOW']) {
          if (v.presetBeacons?.[pKey]) {
            v.presetBeacons[pKey].visible = Boolean(presets[pKey]) && (f === 'ALL' || f === pKey);
          }
        }
      }
    }
  }

  evaluateRobot(robotKey) {
    let tel = null;
    if (robotKey === 'arm6dof' && this.app?.arm6DOF) {
      tel = analyzeSerialSingularity(this.app.arm6DOF);
    } else if (robotKey === 'palletizer' && this.app?.heavyPalletizer) {
      tel = analyzeSerialSingularity(this.app.heavyPalletizer);
    } else if (robotKey === 'delta' && this.app?.deltaRobot) {
      const kin = this.app.deltaPendant?.kinematics || this.app.deltaRobot.kinEngine;
      tel = analyzeDeltaSingularity(this.app.deltaRobot, kin);
    }
    if (tel) {
      this.lastTelemetry[robotKey] = tel;
    }
    return tel;
  }

  handleJogFeedback(robotKey, coordMode, jogRes) {
    const tel = this.evaluateRobot(robotKey);
    const s = jogRes?.singularity || null;
    if (s) {
      this.lastJogFeedback[robotKey] = {
        ...s,
        coordMode,
        timestamp: performance.now()
      };
    }

    if (!s || s.bypassedInJoint) {
      if (coordMode === 'JOINT' && this.overloadLatched[robotKey]) {
        this.resetOverload(robotKey);
      }
      this.app?.syncSingularityUI?.(robotKey);
      return;
    }

    if (s.isJerking || s.overloadTripped) {
      const pos = tel?.pWrist || tel?.pTcp || null;
      this.triggerOverloadBeacon(pos, Boolean(s.overloadTripped));
      this.playSingularitySound(Boolean(s.overloadTripped));
    }

    if (s.overloadTripped) {
      const errMsg = `🚨 [ALARM 4410 QUÁ TẢI KỲ DỊ] det(J)=${s.minAbsDet.toFixed(4)} | Tải=${s.peakLoadPct}% (${s.spikingJoints.join(',') || 'J'}) trong hệ [${coordMode}]. Đổi sang [JOINT], bấm [CANCEL] trên Teach hoặc bấm [RESET QUÁ TẢI]!`;
      this.overloadLatched[robotKey] = {
        detJ: s.minAbsDet,
        peakLoadPct: s.peakLoadPct,
        spikingJoints: s.spikingJoints,
        coordMode,
        message: errMsg
      };
      if (this.app?.vipaHMI) {
        this.app.vipaHMI.addAlarm('ALM-4410', 'EMERGENCY', errMsg);
      }
    }

    this.app?.syncSingularityUI?.(robotKey);
  }

  resetOverload(robotKey = null) {
    if (robotKey) {
      this.overloadLatched[robotKey] = null;
      this.lastJogFeedback[robotKey] = null;
    } else {
      this.overloadLatched.arm6dof = null;
      this.overloadLatched.palletizer = null;
      this.overloadLatched.delta = null;
      this.lastJogFeedback.arm6dof = null;
      this.lastJogFeedback.palletizer = null;
      this.lastJogFeedback.delta = null;
    }
    if (this._overloadGroup) {
      this._overloadGroup.visible = false;
    }
    this._overloadBeaconTimer = 0;
    this.app?.syncSingularityUI?.();
    this.app?.markSceneDirty?.();
  }

  triggerOverloadBeacon(worldPos, persistent = false) {
    if (!this._overloadGroup || !worldPos) return;
    this._overloadGroup.position.copy(worldPos);
    this._overloadGroup.visible = true;
    this._overloadBeaconTimer = persistent ? 9999 : 1.4;
    this.app?.markSceneDirty?.();
  }

  playSingularitySound(isOverload = false) {
    const now = performance.now();
    if (now - this._lastSoundTime < 220) return;
    this._lastSoundTime = now;

    const se = this.app?.soundEngine;
    const ctx = se?.audioCtx;
    if (!ctx || ctx.state !== 'running' || se?.isMuted) return;

    try {
      const t0 = ctx.currentTime;
      const osc = ctx.createOscillator();
      const gain = ctx.createGain();
      osc.type = isOverload ? 'sawtooth' : 'triangle';
      osc.frequency.setValueAtTime(isOverload ? 210 : 340, t0);
      osc.frequency.exponentialRampToValueAtTime(isOverload ? 95 : 520, t0 + (isOverload ? 0.24 : 0.11));
      gain.gain.setValueAtTime(isOverload ? 0.10 : 0.05, t0);
      gain.gain.exponentialRampToValueAtTime(0.001, t0 + (isOverload ? 0.26 : 0.13));
      osc.connect(gain);
      gain.connect(se.masterGain || ctx.destination);
      osc.start(t0);
      osc.stop(t0 + (isOverload ? 0.27 : 0.14));
    } catch (_) {
      // Ignore audio edge cases
    }
  }

  _openPendantForTest(pendant) {
    if (!pendant) return;
    if (!pendant.isPendantVisible?.()) {
      pendant.showFloating?.();
    }
    if (
      pendant.dockMode === 'floating' &&
      pendant.floatingHost &&
      !this.app?.isRightPanelCollapsed &&
      pendant.windowPos?.x === null
    ) {
      pendant.floatingHost.style.left = '16px';
      pendant.floatingHost.style.top = '68px';
      pendant.floatingHost.style.right = 'auto';
    }
  }

  moveToTestPreset(robotKey, presetKey) {
    const presetMap = SINGULARITY_TEST_PRESETS[robotKey];
    const preset = presetMap ? presetMap[presetKey] : null;
    if (!preset) return false;

    this.app?.pauseAutoDemoFromTeach?.();
    this.app?.collisionEngine?.resetAlarm(robotKey);
    this.resetOverload(robotKey);
    if (this.app?.robotCollisions) {
      this.app.robotCollisions[robotKey] = false;
    }

    this.selectedRobot = robotKey;
    this.visualFilter = presetKey || 'ALL';
    this.visible3D = true;
    this._refreshGroupVisibility();
    this.activeGuideText = preset.guide;

    const showGizmo = (this.app?.customCoordsVisible !== false);

    if (robotKey === 'arm6dof' && this.app?.arm6DOF) {
      const a = preset.angles;
      this.app.arm6DOF.setJointAngles(a.s, a.l, a.u, a.r, a.b, a.t);
      this.app.updateArmUIFromModel?.();
      this.app.switchCamera?.('arm');

      if (this.app.teachPendant) {
        const tp = this.app.teachPendant;
        tp.robotMode = 0; // TEACH
        tp.deadmanState = 1;
        tp.servoReady = true;
        tp.servoOn = true;
        tp.showCoordGizmo = showGizmo;
        this._openPendantForTest(tp);
        tp.setCoordinateMode?.(preset.coord);
        tp.syncCoordToggleUI?.();
        tp.updatePendantDisplay?.();
        tp.updateLiveReadouts?.();
        tp.setHumanMessage(preset.guide, 'warning');
      }
    } else if (robotKey === 'palletizer' && this.app?.heavyPalletizer) {
      const a = preset.angles;
      this.app.heavyPalletizer.state = 'IDLE';
      this.app.heavyPalletizer.setJointAngles(a.j1, a.j2, a.j3, a.j4, a.j5, a.j6);
      this.app.updatePalletizerUIFromModel?.();
      this.app.switchCamera?.('palletizer');

      if (this.app.palletizerPendant) {
        const pp = this.app.palletizerPendant;
        pp.robotMode = 0; // TEACH
        pp.deadmanState = 1;
        pp.servoReady = true;
        pp.servoOn = true;
        pp.showCoordGizmo = showGizmo;
        this._openPendantForTest(pp);
        pp.setCoordinateMode?.(preset.coord);
        pp.syncCoordToggleUI?.();
        pp.updatePendantDisplay?.();
        pp.updateLiveReadouts?.();
        pp.setHumanMessage(preset.guide, 'warning');
      }
    } else if (robotKey === 'delta' && this.app?.deltaRobot) {
      const p = preset.pos;
      this.app.deltaRobot.setDeltaCartesian(p.x, p.y, p.z, p.yaw || 0);
      this.app.updateDeltaUIFromModel?.();
      this.app.switchCamera?.('delta');

      if (this.app.deltaPendant) {
        const dp = this.app.deltaPendant;
        if (dp.isAutoRunning || dp.isSingleCycle) dp.stopCycle();
        dp.showCoordGizmo = showGizmo;
        this._openPendantForTest(dp);
        dp.setCoordinateMode?.(preset.coord);
        dp.syncCoordToggleUI?.();
        dp.updateKinematicsPose?.(p.x, p.y, p.z, p.yaw || 0);
        dp.updateLiveDisplay?.();
        dp.setPrompt(preset.guide, 'warning');
      }
    }

    this.evaluateRobot(robotKey);
    this.updateVisuals(0.016);
    this.app?.syncSingularityUI?.(robotKey);
    this.app?.markSceneDirty?.();
    return true;
  }

  hasActiveVisual() {
    return Boolean(this.visible3D || (this._overloadGroup && this._overloadGroup.visible));
  }

  updateVisuals(dt = 0.016) {
    this._pulseTime += dt;

    if (this.visible3D) {
      for (const robotKey of ['arm6dof', 'palletizer']) {
        const vis = this._robotVisuals[robotKey];
        const robot = robotKey === 'arm6dof' ? this.app?.arm6DOF : this.app?.heavyPalletizer;
        if (!vis || !vis.group || !vis.group.visible || !robot) continue;

        const desc = getSerial6DOFDescriptor(robot);
        const tel = this.evaluateRobot(robotKey);
        if (desc && tel) {
          vis.wristGroup.position.copy(tel.pWrist);

          // Align J4 axis beam & J6 axis beam so user visually sees them align collinearly when J5 -> 0°
          const up = new THREE.Vector3(0, 1, 0);
          const qMat = new THREE.Matrix3();
          if (desc.groups[3]) {
            qMat.setFromMatrix4(desc.groups[3].matrixWorld);
            const w4 = desc.localAxes[3].clone().applyMatrix3(qMat).normalize();
            vis.j4Beam.quaternion.setFromUnitVectors(up, w4);
          }
          if (desc.groups[5]) {
            qMat.setFromMatrix4(desc.groups[5].matrixWorld);
            const w6 = desc.localAxes[5].clone().applyMatrix3(qMat).normalize();
            vis.j6Beam.quaternion.setFromUnitVectors(up, w6);
            vis.wristRing.quaternion.setFromUnitVectors(new THREE.Vector3(0, 0, 1), w6);
          }

          const isWristCrit = tel.wristRisk >= 60;
          vis.wristRingMat.color.setHex(isWristCrit ? 0xef4444 : 0xa855f7);
          const ws = isWristCrit ? (1.0 + 0.16 * Math.sin(this._pulseTime * 9.0)) : 1.0;
          vis.wristRing.scale.set(ws, ws, ws);

          for (const key of ['WRIST', 'SHOULDER', 'ELBOW']) {
            const oct = vis.presetBeacons[key];
            if (oct) oct.rotation.y += dt * 1.8;
          }
        }
      }
    }

    if (this._overloadGroup && this._overloadGroup.visible) {
      const hasLatched = Boolean(
        this.overloadLatched.arm6dof ||
        this.overloadLatched.palletizer ||
        this.overloadLatched.delta
      );
      if (!hasLatched) {
        this._overloadBeaconTimer -= dt;
        if (this._overloadBeaconTimer <= 0) {
          this._overloadGroup.visible = false;
          return;
        }
      }
      const s = 1.0 + 0.25 * Math.sin(this._pulseTime * 11.0);
      this._overloadRingA.scale.set(s, s, s);
      this._overloadRingB.rotation.x += dt * 5.0;
      this._overloadRingB.rotation.y += dt * 3.5;
    }
  }
}
