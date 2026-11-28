import * as THREE from 'three';

/**
 * CoordinateFrameEngine.js
 *
 * Unified Industrial Coordinate System Engine & Live 3D Gizmo for:
 * - Yaskawa MotoMINI / GP12 6-DOF Articulated Arm
 * - KUKA KR210 / GP180 6-DOF Heavy Palletizer
 * - FANUC M-1iA 3-DOF / 4-DOF Parallel Delta Robot
 *
 * Supported Coordinate Frames:
 * - JOINT : Joint-space individual servo axes (S,L,U,R,B,T or M1,M2,M3,Yaw)
 * - WORLD : Global 3D Factory World Frame (Three.js Y-Up)
 * - BASE  : Industrial Robot Base Frame (ISO Z-Up, +X forward into cell)
 * - TOOL  : End-Effector Local Frame attached to TCP (+Zt plunges out of suction cup)
 * - CYL   : Cylindrical Frame around J1 base swivel (θ, R, Z)
 * - USER  : Customizable User Frame UF#1 (Yaw, Pitch, Roll offsets from BASE)
 */

export const SERIAL_COORD_MODES = ['JOINT', 'WORLD', 'BASE', 'TOOL', 'CYL', 'USER'];
export const DELTA_COORD_MODES = ['BASE', 'JOINT', 'WORLD', 'TOOL', 'USER'];

export const COORD_META = {
  JOINT: {
    id: 'JOINT',
    label: 'JOINT (Khớp trục)',
    short: 'JOINT',
    icon: '☵',
    symbol: '☵',
    color: '#38bdf8',
    desc: 'Điều khiển độc lập từng khớp động cơ (S, L, U, R, B, T hoặc M1..M3, Yaw).',
    serialKeys: [['S -', 'S +'], ['L -', 'L +'], ['U -', 'U +'], ['R -', 'R +'], ['B -', 'B +'], ['T -', 'T +']],
    serialTags: ['j', 'j', 'j', 'j', 'j', 'j'],
    deltaKeys: [['M1 -', 'M1 +'], ['M2 -', 'M2 +'], ['M3 -', 'M3 +'], ['Yaw -', 'Yaw +']],
    deltaAxisNames: ['M1 (0°)', 'M2 (120°)', 'M3 (240°)', 'YAW (θ4)'],
    deltaTags: ['j', 'j', 'j', 'w']
  },
  WORLD: {
    id: 'WORLD',
    label: 'WORLD (Thế giới)',
    short: 'WORLD',
    icon: '🌐',
    symbol: '🌐',
    color: '#22c55e',
    desc: 'Hệ tọa độ nhà xưởng (Three.js Y-Up): Xw ngang, Yw thẳng đứng lên (+Y), Zw sâu (+Z).',
    serialKeys: [['Xw -', 'Xw +'], ['Yw -', 'Yw +'], ['Zw -', 'Zw +'], ['Rx -', 'Rx +'], ['Ry -', 'Ry +'], ['Rz -', 'Rz +']],
    serialTags: ['x', 'y', 'z', 'x', 'y', 'z'],
    deltaKeys: [['Xw -', 'Xw +'], ['Yw -', 'Yw +'], ['Zw -', 'Zw +'], ['Yaw -', 'Yaw +']],
    deltaAxisNames: ['TRỤC Xw (NGANG)', 'TRỤC Yw (ĐỘ CAO)', 'TRỤC Zw (SÂU)', 'XOAY YAW (θ4)'],
    deltaTags: ['x', 'y', 'z', 'w']
  },
  BASE: {
    id: 'BASE',
    label: 'BASE (Đế Robot Z-Up)',
    short: 'BASE',
    icon: '⊞',
    symbol: '⊞',
    color: '#f59e0b',
    desc: 'Hệ tọa độ gốc chân đế chuẩn công nghiệp (ISO Z-Up): +Xb hướng vùng làm việc, +Zb hướng lên.',
    serialKeys: [['Xb -', 'Xb +'], ['Yb -', 'Yb +'], ['Zb -', 'Zb +'], ['Rx -', 'Rx +'], ['Ry -', 'Ry +'], ['Rz -', 'Rz +']],
    serialTags: ['x', 'y', 'z', 'x', 'y', 'z'],
    deltaKeys: [['X -', 'X +'], ['Y -', 'Y +'], ['Z -', 'Z +'], ['Yaw -', 'Yaw +']],
    deltaAxisNames: ['TRỤC Xb (NGANG)', 'TRỤC Yb (DỌC)', 'TRỤC Zb (CAO)', 'XOAY YAW (θ4)'],
    deltaTags: ['x', 'y', 'z', 'w']
  },
  TOOL: {
    id: 'TOOL',
    label: 'TOOL (Đầu công tác TCP)',
    short: 'TOOL',
    icon: '⛯',
    symbol: '⛯',
    color: '#f43f5e',
    desc: 'Gắn chặt vào đầu gắp TCP: +Zt tiến dọc hướng mũi giác hút, RxT/RyT/RzT xoay quanh đầu gắp.',
    serialKeys: [['Xt -', 'Xt +'], ['Yt -', 'Yt +'], ['Zt -', 'Zt +'], ['RxT -', 'RxT +'], ['RyT -', 'RyT +'], ['RzT -', 'RzT +']],
    serialTags: ['x', 'y', 'z', 'x', 'y', 'z'],
    deltaKeys: [['Xt -', 'Xt +'], ['Yt -', 'Yt +'], ['Zt -', 'Zt +'], ['RzT -', 'RzT +']],
    deltaAxisNames: ['TOOL Xt', 'TOOL Yt', 'TOOL Zt (CHỌC)', 'TOOL RzT (YAW)'],
    deltaTags: ['x', 'y', 'z', 'w']
  },
  CYL: {
    id: 'CYL',
    label: 'CYLINDRICAL (Tọa độ Trụ)',
    short: 'CYL',
    icon: '◎',
    symbol: '◎',
    color: '#a855f7',
    desc: 'Tọa độ trụ quanh trục đế J1: θ xoay vòng quanh đế, R vươn/thu bán kính, Z nâng/hạ độ cao.',
    serialKeys: [['θ -', 'θ +'], ['R -', 'R +'], ['Z -', 'Z +'], ['Rx -', 'Rx +'], ['Ry -', 'Ry +'], ['Rz -', 'Rz +']],
    serialTags: ['y', 'x', 'z', 'x', 'y', 'z'],
    deltaKeys: [['X -', 'X +'], ['Y -', 'Y +'], ['Z -', 'Z +'], ['Yaw -', 'Yaw +']],
    deltaAxisNames: ['X', 'Y', 'Z', 'Yaw'],
    deltaTags: ['x', 'y', 'z', 'w']
  },
  USER: {
    id: 'USER',
    label: 'USER FRAME (Hệ người dùng UF#1)',
    short: 'USER',
    icon: '📐',
    symbol: '📐',
    color: '#06b6d4',
    desc: 'Hệ tọa độ người dùng UF#1 tùy biến góc xoay Yaw / Pitch / Roll theo mặt phẳng bàn gá.',
    serialKeys: [['Xu -', 'Xu +'], ['Yu -', 'Yu +'], ['Zu -', 'Zu +'], ['RxU -', 'RxU +'], ['RyU -', 'RyU +'], ['RzU -', 'RzU +']],
    serialTags: ['x', 'y', 'z', 'x', 'y', 'z'],
    deltaKeys: [['Xu -', 'Xu +'], ['Yu -', 'Yu +'], ['Zu -', 'Zu +'], ['RzU -', 'RzU +']],
    deltaAxisNames: ['USER Xu', 'USER Yu', 'USER Zu', 'USER RzU (YAW)'],
    deltaTags: ['x', 'y', 'z', 'w']
  }
};

export const USER_FRAME_PRESETS = {
  ZERO: { yaw: 0, pitch: 0, roll: 0, label: '0° (Khớp Base)' },
  ROT30: { yaw: 30, pitch: 0, roll: 0, label: 'Xoay 30°' },
  ROT45: { yaw: 45, pitch: 0, roll: 0, label: 'Xoay 45°' },
  TILT15: { yaw: 0, pitch: 15, roll: 0, label: 'Nghiêng 15°' }
};

/**
 * Returns unified joint & group descriptor for either ArticulatedArm6DOF or HeavyPalletizerRobot
 */
export function getSerial6DOFDescriptor(robot) {
  if (!robot || !robot.angles) return null;

  const isArm6DOF = ('s' in robot.angles);
  if (isArm6DOF) {
    return {
      type: 'arm6dof',
      keys: ['s', 'l', 'u', 'r', 'b', 't'],
      groups: [robot.j1Group, robot.j2Group, robot.j3Group, robot.j4Group, robot.j5Group, robot.j6Group],
      localAxes: [
        new THREE.Vector3(0, 1, 0), // S: +Y
        new THREE.Vector3(0, 0, 1), // L: +Z
        new THREE.Vector3(0, 0, 1), // U: +Z
        new THREE.Vector3(1, 0, 0), // R: +X
        new THREE.Vector3(0, 0, 1), // B: +Z
        new THREE.Vector3(1, 0, 0)  // T: +X
      ],
      j6AxisSign: 1,
      tcpMarker: robot.tcpMarker,
      basePosition: robot.basePosition || new THREE.Vector3(-1.25, 0, -0.86),
      jointLimits: robot.jointLimits
    };
  }

  // HeavyPalletizerRobot (KUKA KR210): j6Group.rotation.x = -rad6
  return {
    type: 'palletizer',
    keys: ['j1', 'j2', 'j3', 'j4', 'j5', 'j6'],
    groups: [robot.j1Group, robot.j2Group, robot.j3Group, robot.j4Group, robot.j5Group, robot.j6Group],
    localAxes: [
      new THREE.Vector3(0, 1, 0),  // J1: +Y
      new THREE.Vector3(0, 0, 1),  // J2: +Z
      new THREE.Vector3(0, 0, 1),  // J3: +Z
      new THREE.Vector3(1, 0, 0),  // J4: +X
      new THREE.Vector3(0, 0, 1),  // J5: +Z
      new THREE.Vector3(-1, 0, 0)  // J6: -X (j6Group.rotation.x = -rad6)
    ],
    j6AxisSign: -1,
    tcpMarker: robot.tcpMarker,
    basePosition: robot.basePosition || new THREE.Vector3(-4.5, 0, -0.65),
    jointLimits: robot.jointLimits
  };
}

function getUserRotationMatrix(userFrame = {}) {
  const yaw = THREE.MathUtils.degToRad(Number(userFrame.yaw) || 0);
  const pitch = THREE.MathUtils.degToRad(Number(userFrame.pitch) || 0);
  const roll = THREE.MathUtils.degToRad(Number(userFrame.roll) || 0);
  // Z-Up convention: Rz(yaw) * Ry(pitch) * Rx(roll)
  const mz = new THREE.Matrix4().makeRotationZ(yaw);
  const my = new THREE.Matrix4().makeRotationY(pitch);
  const mx = new THREE.Matrix4().makeRotationX(roll);
  return mz.multiply(my).multiply(mx);
}

/**
 * Computes orthonormal right-handed basis { origin, ex, ey, ez, labels, title }
 * in Three.js World Coordinates for a 6-DOF serial robot.
 */
export function getSerialFrameBasis(robot, coordMode = 'WORLD', userFrame = { yaw: 0, pitch: 0, roll: 0 }) {
  const desc = getSerial6DOFDescriptor(robot);
  if (!desc || !desc.tcpMarker) return null;

  robot.root.updateMatrixWorld(true);
  const origin = new THREE.Vector3();
  desc.tcpMarker.getWorldPosition(origin);

  const ex = new THREE.Vector3(1, 0, 0);
  const ey = new THREE.Vector3(0, 1, 0);
  const ez = new THREE.Vector3(0, 0, 1);
  let labels = ['X', 'Y', 'Z'];
  let title = coordMode;

  if (coordMode === 'WORLD' || coordMode === 'CARTESIAN') {
    labels = ['Xw', 'Yw', 'Zw'];
    title = 'WORLD (Y-UP)';
  } else if (coordMode === 'BASE') {
    if (desc.type === 'arm6dof') {
      // Arm faces +Z toward Conveyor 2
      ex.set(0, 0, 1);
      ey.set(1, 0, 0);
      ez.set(0, 1, 0);
    } else {
      // Palletizer faces -Z toward Conveyor 3 & AGV
      ex.set(0, 0, -1);
      ey.set(-1, 0, 0);
      ez.set(0, 1, 0);
    }
    labels = ['Xb', 'Yb', 'Zb'];
    title = 'BASE (Z-UP)';
  } else if (coordMode === 'TOOL') {
    const bx = new THREE.Vector3();
    const by = new THREE.Vector3();
    const bz = new THREE.Vector3();
    desc.tcpMarker.matrixWorld.extractBasis(bx, by, bz);
    bx.normalize();
    by.normalize();
    bz.normalize();

    if (desc.type === 'arm6dof') {
      // +X of j6 points straight out of suction cups (downward when b = -90 - (l+u))
      ex.copy(by);
      ey.copy(bz);
      ez.copy(bx);
    } else {
      // HeavyPalletizer gripperAssembly has rotation.z = +PI/2 so -by points out of suction cups
      ex.copy(bx);
      ey.copy(bz);
      ez.copy(by).negate();
    }
    labels = ['Xt', 'Yt', 'Zt'];
    title = 'TOOL (TCP)';
  } else if (coordMode === 'CYL') {
    const dx = origin.x - desc.basePosition.x;
    const dz = origin.z - desc.basePosition.z;
    const r = Math.hypot(dx, dz);
    if (r > 1e-4) {
      ex.set(dx / r, 0, dz / r);
    } else {
      const sRad = THREE.MathUtils.degToRad(robot.angles[desc.keys[0]] || 0);
      ex.set(Math.cos(sRad), 0, -Math.sin(sRad));
    }
    ez.set(0, 1, 0);
    ey.crossVectors(ez, ex).normalize(); // +θ matches positive J1 swivel
    labels = ['R', 'θ', 'Z'];
    title = 'CYLINDRICAL';
  } else if (coordMode === 'USER') {
    const baseEx = desc.type === 'arm6dof' ? new THREE.Vector3(0, 0, 1) : new THREE.Vector3(0, 0, -1);
    const baseEy = desc.type === 'arm6dof' ? new THREE.Vector3(1, 0, 0) : new THREE.Vector3(-1, 0, 0);
    const baseEz = new THREE.Vector3(0, 1, 0);

    const mBase = new THREE.Matrix4().makeBasis(baseEx, baseEy, baseEz);
    const mUser = getUserRotationMatrix(userFrame);
    mBase.multiply(mUser);
    mBase.extractBasis(ex, ey, ez);
    ex.normalize();
    ey.normalize();
    ez.normalize();
    labels = ['Xu', 'Yu', 'Zu'];
    title = `USER UF#1 (${Number(userFrame?.yaw || 0)}°)`;
  } else if (coordMode === 'JOINT') {
    labels = ['X', 'Y', 'Z'];
    title = 'JOINT SPACE';
  }

  return { origin, ex, ey, ez, labels, title };
}

/**
 * Computes orthonormal right-handed basis in Three.js World Coordinates for Delta Robot
 */
export function getDeltaFrameBasis(deltaRobot, coordMode = 'BASE', userFrame = { yaw: 0, pitch: 0, roll: 0 }) {
  if (!deltaRobot || !deltaRobot.root) return null;
  deltaRobot.root.updateMatrixWorld(true);

  const origin = deltaRobot.getEndEffectorWorldPosition
    ? deltaRobot.getEndEffectorWorldPosition()
    : new THREE.Vector3().copy(deltaRobot.basePosition);

  const ex = new THREE.Vector3(1, 0, 0);
  const ey = new THREE.Vector3(0, 1, 0);
  const ez = new THREE.Vector3(0, 0, 1);
  let labels = ['X', 'Y', 'Z'];
  let title = coordMode;

  if (coordMode === 'WORLD') {
    labels = ['Xw', 'Yw', 'Zw'];
    title = 'WORLD (Y-UP)';
  } else if (coordMode === 'BASE') {
    // Delta local kinematics: X = Three.X, Y = Three.Z, Z = Three.Y (upward +Y when jogging Z+)
    ex.set(1, 0, 0);
    ey.set(0, 0, 1);
    ez.set(0, 1, 0);
    labels = ['Xb', 'Yb', 'Zb'];
    title = 'DELTA BASE';
  } else if (coordMode === 'TOOL') {
    const yawRad = deltaRobot.theta4 || 0;
    const c = Math.cos(yawRad);
    const s = Math.sin(yawRad);
    // toolFlange rotates around +Y by theta4: +Xt = (c, 0, -s), +Yt = (s, 0, c), +Zt = (0, -1, 0) plunge down
    ex.set(c, 0, -s).normalize();
    ey.set(s, 0, c).normalize();
    ez.set(0, -1, 0);
    labels = ['Xt', 'Yt', 'Zt'];
    title = `TOOL (${THREE.MathUtils.radToDeg(yawRad).toFixed(0)}°)`;
  } else if (coordMode === 'USER') {
    // Base basis in Three.js: Delta X -> +X, Delta Y -> +Z, Delta Z -> +Y
    // Right-handed Delta frame: ex=(1,0,0), ey=(0,0,-1) or treat Delta frame (X,Y,Z_up) mapped to Three.js (x, z, y)
    const mUser = getUserRotationMatrix(userFrame);
    const ux = new THREE.Vector3(1, 0, 0).applyMatrix4(mUser).normalize();
    const uy = new THREE.Vector3(0, 1, 0).applyMatrix4(mUser).normalize();
    const uz = new THREE.Vector3(0, 0, 1).applyMatrix4(mUser).normalize();
    // Map Delta (x, y, z) -> Three.js (x, z, y)
    ex.set(ux.x, ux.z, ux.y).normalize();
    ey.set(uy.x, uy.z, uy.y).normalize();
    ez.set(uz.x, uz.z, uz.y).normalize();
    labels = ['Xu', 'Yu', 'Zu'];
    title = `USER UF#1 (${Number(userFrame?.yaw || 0)}°)`;
  } else if (coordMode === 'JOINT') {
    ex.set(1, 0, 0);
    ey.set(0, 0, 1);
    ez.set(0, 1, 0);
    labels = ['X', 'Y', 'Z'];
    title = 'JOINT (M1..M3)';
  }

  return { origin, ex, ey, ez, labels, title };
}

/**
 * Computes exact 6x6 matrix determinant using Gaussian elimination with partial pivoting
 */
export function det6x6(M) {
  const A = M.map(row => [...row]);
  let det = 1.0;
  for (let i = 0; i < 6; i++) {
    let pivotRow = i;
    let maxVal = Math.abs(A[i][i]);
    for (let r = i + 1; r < 6; r++) {
      const val = Math.abs(A[r][i]);
      if (val > maxVal) {
        maxVal = val;
        pivotRow = r;
      }
    }
    if (maxVal < 1e-12) return 0;
    if (pivotRow !== i) {
      const tmp = A[i];
      A[i] = A[pivotRow];
      A[pivotRow] = tmp;
      det = -det;
    }
    det *= A[i][i];
    for (let r = i + 1; r < 6; r++) {
      const factor = A[r][i] / A[i][i];
      if (factor === 0) continue;
      for (let c = i + 1; c < 6; c++) {
        A[r][c] -= factor * A[i][c];
      }
    }
  }
  return det;
}

/**
 * Computes the live 6x6 Geometric Jacobian J(q), det(J), and key joint positions
 * for either ArticulatedArm6DOF or HeavyPalletizerRobot
 */
export function computeSerialGeometricJacobian(robot) {
  const desc = getSerial6DOFDescriptor(robot);
  if (!desc || !desc.tcpMarker) return null;

  robot.root.updateMatrixWorld(true);
  const pTcp = new THREE.Vector3();
  const qTcp = new THREE.Quaternion();
  desc.tcpMarker.getWorldPosition(pTcp);
  desc.tcpMarker.getWorldQuaternion(qTcp);

  const pWrist = new THREE.Vector3();
  if (desc.groups[4]) {
    desc.groups[4].getWorldPosition(pWrist);
  } else {
    pWrist.copy(pTcp);
  }

  const pElbow = new THREE.Vector3();
  if (desc.groups[2]) {
    desc.groups[2].getWorldPosition(pElbow);
  } else {
    pElbow.copy(pWrist);
  }

  const J = Array.from({ length: 6 }, () => new Array(6).fill(0));
  const pJoint = new THREE.Vector3();
  const rMat = new THREE.Matrix3();
  const wAxis = new THREE.Vector3();
  const diffVec = new THREE.Vector3();
  const crossVec = new THREE.Vector3();
  const jointAxesWorld = [];

  for (let j = 0; j < 6; j++) {
    const grp = desc.groups[j];
    grp.getWorldPosition(pJoint);
    rMat.setFromMatrix4(grp.matrixWorld);
    wAxis.copy(desc.localAxes[j]).applyMatrix3(rMat).normalize();
    jointAxesWorld.push({ pos: pJoint.clone(), axis: wAxis.clone() });

    diffVec.subVectors(pTcp, pJoint);
    crossVec.crossVectors(wAxis, diffVec);

    J[0][j] = crossVec.x;
    J[1][j] = crossVec.y;
    J[2][j] = crossVec.z;
    J[3][j] = wAxis.x;
    J[4][j] = wAxis.y;
    J[5][j] = wAxis.z;
  }

  const detJ = det6x6(J);
  return {
    J,
    detJ,
    absDetJ: Math.abs(detJ),
    pTcp,
    qTcp,
    pWrist,
    pElbow,
    pBase: desc.basePosition.clone(),
    jointAxesWorld,
    desc
  };
}

/**
 * Solves 6x6 linear system A * x = b using Gaussian elimination with partial pivoting
 */
function solveLinear6x6(A, b) {
  const n = 6;
  const M = A.map((row, i) => [...row, b[i]]);

  for (let col = 0; col < n; col++) {
    let pivotRow = col;
    let maxVal = Math.abs(M[col][col]);
    for (let r = col + 1; r < n; r++) {
      const val = Math.abs(M[r][col]);
      if (val > maxVal) {
        maxVal = val;
        pivotRow = r;
      }
    }
    if (maxVal < 1e-10) return null;

    if (pivotRow !== col) {
      const tmp = M[col];
      M[col] = M[pivotRow];
      M[pivotRow] = tmp;
    }

    const diag = M[col][col];
    for (let r = col + 1; r < n; r++) {
      const factor = M[r][col] / diag;
      if (factor === 0) continue;
      for (let c = col; c <= n; c++) {
        M[r][c] -= factor * M[col][c];
      }
    }
  }

  const x = new Array(n).fill(0);
  for (let i = n - 1; i >= 0; i--) {
    let sum = M[i][n];
    for (let j = i + 1; j < n; j++) {
      sum -= M[i][j] * x[j];
    }
    x[i] = sum / M[i][i];
  }
  return x;
}

/**
 * Converts orientation error quaternion qErr = qTarget * qCurrent^-1 into 3D rotation vector (radians)
 */
function quatErrorToAxisAngle(qTarget, qCurrent) {
  const qInv = qCurrent.clone().invert();
  const qErr = new THREE.Quaternion().multiplyQuaternions(qTarget, qInv);
  if (qErr.w < 0) {
    qErr.x = -qErr.x;
    qErr.y = -qErr.y;
    qErr.z = -qErr.z;
    qErr.w = -qErr.w;
  }
  const vecLen = Math.hypot(qErr.x, qErr.y, qErr.z);
  if (vecLen < 1e-9) {
    return new THREE.Vector3(0, 0, 0);
  }
  const angle = 2.0 * Math.atan2(vecLen, Math.min(1.0, qErr.w));
  const scale = angle / vecLen;
  return new THREE.Vector3(qErr.x * scale, qErr.y * scale, qErr.z * scale);
}

/**
 * Performs one incremental jog step on a 6-DOF serial manipulator in any coordinate mode:
 * 'JOINT', 'WORLD', 'BASE', 'TOOL', 'CYL', 'USER'
 *
 * Includes real-time Singularity Velocity Explosion / Jerk / Servo Overload simulation when det(J) -> 0
 * in Cartesian coordinate modes, while JOINT mode remains 100% immune to singularities.
 */
export function jogSerial6DOF(robot, coordMode, axisIndex, dir, stepM, stepDeg, options = {}) {
  const desc = getSerial6DOFDescriptor(robot);
  if (!desc || !desc.tcpMarker) {
    return { success: false, reason: 'Không tìm thấy mô hình động học 6-DOF.' };
  }

  const keys = desc.keys;
  const origAngles = { ...robot.angles };
  const singularityMode = options.singularityMode || 'REALISTIC_JERK';

  const applyAngles = (qObj) => {
    robot.setJointAngles(
      qObj[keys[0]],
      qObj[keys[1]],
      qObj[keys[2]],
      qObj[keys[3]],
      qObj[keys[4]],
      qObj[keys[5]]
    );
  };

  // 1. JOINT Space Jogging (Immune to Jacobian Singularities — never inverts J)
  if (coordMode === 'JOINT') {
    const q = { ...origAngles };
    const k = keys[axisIndex];
    const lim = desc.jointLimits[k];
    const prevVal = q[k];
    q[k] += dir * stepDeg;
    if (lim) q[k] = THREE.MathUtils.clamp(q[k], lim.min, lim.max);

    if (options.autoLevelJ5 && desc.type === 'palletizer' && (axisIndex === 1 || axisIndex === 2)) {
      const lim5 = desc.jointLimits.j5;
      q.j5 = THREE.MathUtils.clamp(-90.0 - (q.j2 + q.j3), lim5.min, lim5.max);
    }

    applyAngles(q);
    const basis = getSerialFrameBasis(robot, 'JOINT', options.userFrame);
    const jac = computeSerialGeometricJacobian(robot);
    if (Math.abs(q[k] - prevVal) < 1e-5) {
      return {
        success: false,
        reason: `Khớp ${k.toUpperCase()} đã chạm giới hạn hành trình [${lim?.min}°, ${lim?.max}°].`,
        basis,
        singularity: {
          bypassedInJoint: true,
          detJ: jac ? jac.detJ : 0,
          absDetJ: jac ? jac.absDetJ : 0,
          minAbsDet: jac ? jac.absDetJ : 0,
          peakLoadPct: 35,
          peakDeltaDeg: 0,
          spikingJoints: [],
          isJerking: false,
          overloadTripped: false,
          dampedActive: false
        }
      };
    }
    return {
      success: true,
      tcpWorld: basis.origin,
      posErrMm: 0,
      oriErrDeg: 0,
      basis,
      singularity: {
        bypassedInJoint: true,
        detJ: jac ? jac.detJ : 0,
        absDetJ: jac ? jac.absDetJ : 0,
        minAbsDet: jac ? jac.absDetJ : 0,
        peakLoadPct: 35,
        peakDeltaDeg: Number(Math.abs(q[k] - prevVal).toFixed(2)),
        spikingJoints: [],
        isJerking: false,
        overloadTripped: false,
        dampedActive: false
      }
    };
  }

  // 2. CYLINDRICAL Axis 0 (θ): Pure base turret rotation preserves R, Z, and wrist posture
  if (coordMode === 'CYL' && axisIndex === 0) {
    const q = { ...origAngles };
    const k0 = keys[0];
    const lim0 = desc.jointLimits[k0];
    const prevVal = q[k0];
    q[k0] += dir * stepDeg;
    if (lim0) q[k0] = THREE.MathUtils.clamp(q[k0], lim0.min, lim0.max);
    applyAngles(q);
    const basis = getSerialFrameBasis(robot, 'CYL', options.userFrame);
    const jac = computeSerialGeometricJacobian(robot);
    if (Math.abs(q[k0] - prevVal) < 1e-5) {
      return {
        success: false,
        reason: `Trục xoay trụ θ (${k0.toUpperCase()}) đã chạm giới hạn [${lim0?.min}°, ${lim0?.max}°].`,
        basis,
        singularity: {
          bypassedInJoint: false,
          detJ: jac ? jac.detJ : 0,
          absDetJ: jac ? jac.absDetJ : 0,
          minAbsDet: jac ? jac.absDetJ : 0,
          peakLoadPct: 35,
          peakDeltaDeg: 0,
          spikingJoints: [],
          isJerking: false,
          overloadTripped: false,
          dampedActive: false
        }
      };
    }
    return {
      success: true,
      tcpWorld: basis.origin,
      posErrMm: 0,
      oriErrDeg: 0,
      basis,
      singularity: {
        bypassedInJoint: false,
        detJ: jac ? jac.detJ : 0,
        absDetJ: jac ? jac.absDetJ : 0,
        minAbsDet: jac ? jac.absDetJ : 0,
        peakLoadPct: 35,
        peakDeltaDeg: Number(Math.abs(q[k0] - prevVal).toFixed(2)),
        spikingJoints: [],
        isJerking: false,
        overloadTripped: false,
        dampedActive: false
      }
    };
  }

  // 3. Geometric Jacobian Inverse / DLS Solver for WORLD, BASE, TOOL, CYL (R,Z,Rx..Rz), USER
  const preJac = computeSerialGeometricJacobian(robot);
  const absDetPre = preJac ? preJac.absDetJ : 1.0;

  // Identify singular proximity type & singular axes from pre-step configuration
  const q5Abs = Math.abs(origAngles[keys[4]] || 0);
  const rWPre = preJac ? Math.hypot(preJac.pWrist.x - preJac.pBase.x, preJac.pWrist.z - preJac.pBase.z) : 1.0;
  const elbowRefDeg = desc.type === 'arm6dof' ? 72.65 : 84.615;
  const elbowDiffDeg = Math.abs((origAngles[keys[2]] || 0) - elbowRefDeg);

  const wristNear = q5Abs < 16;
  const shoulderNear = rWPre < 0.25;
  const elbowNear = elbowDiffDeg < 20;

  let singularJointIndices = [];
  if (wristNear) singularJointIndices.push(3, 5);
  if (shoulderNear) singularJointIndices.push(0);
  if (elbowNear) singularJointIndices.push(1, 2);
  if (singularJointIndices.length === 0) {
    // Fallback to closest geometric singularity
    const wScore = q5Abs / 18;
    const sScore = rWPre / 0.24;
    const eScore = elbowDiffDeg / 22;
    if (wScore <= sScore && wScore <= eScore) singularJointIndices = [3, 5];
    else if (sScore <= eScore) singularJointIndices = [0];
    else singularJointIndices = [1, 2];
  }
  singularJointIndices = [...new Set(singularJointIndices)];

  const basis0 = getSerialFrameBasis(robot, coordMode, options.userFrame);
  const p0 = new THREE.Vector3();
  const q0 = new THREE.Quaternion();
  desc.tcpMarker.getWorldPosition(p0);
  desc.tcpMarker.getWorldQuaternion(q0);

  const axesVecs = [basis0.ex, basis0.ey, basis0.ez];
  const pTarget = p0.clone();
  const qTarget = q0.clone();

  const isTranslation = (axisIndex <= 2);
  let moveDirVec = null;

  if (coordMode === 'CYL') {
    if (axisIndex === 1) {
      moveDirVec = basis0.ex.clone();
      pTarget.addScaledVector(moveDirVec, dir * stepM);
    } else if (axisIndex === 2) {
      moveDirVec = basis0.ez.clone();
      pTarget.addScaledVector(moveDirVec, dir * stepM);
    } else {
      const rotAxis = axesVecs[axisIndex - 3];
      const dq = new THREE.Quaternion().setFromAxisAngle(rotAxis, dir * THREE.MathUtils.degToRad(stepDeg));
      qTarget.premultiply(dq).normalize();
    }
  } else {
    if (isTranslation) {
      moveDirVec = axesVecs[axisIndex].clone();
      pTarget.addScaledVector(moveDirVec, dir * stepM);
    } else {
      const rotAxis = axesVecs[axisIndex - 3];
      const dq = new THREE.Quaternion().setFromAxisAngle(rotAxis, dir * THREE.MathUtils.degToRad(stepDeg));
      qTarget.premultiply(dq).normalize();
    }
  }

  const workAngles = { ...origAngles };
  const pJoint = new THREE.Vector3();
  const rMat = new THREE.Matrix3();
  const wAxis = new THREE.Vector3();
  const pCur = new THREE.Vector3();
  const qCur = new THREE.Quaternion();
  const diffVec = new THREE.Vector3();
  const crossVec = new THREE.Vector3();

  const MAX_ITER = 8;
  const nearSingularRealistic = (singularityMode === 'REALISTIC_JERK' && absDetPre < 0.065);
  const inActiveJerkZone = (singularityMode === 'REALISTIC_JERK' && absDetPre < 0.040);

  const MAX_STEP_RAD = singularityMode === 'DAMPED_SAFE'
    ? THREE.MathUtils.degToRad(10.0)
    : THREE.MathUtils.degToRad(nearSingularRealistic ? 26.0 : 12.0);

  const lambdaLow = singularityMode === 'DAMPED_SAFE'
    ? (0.015 + 0.085 * Math.exp(-absDetPre / 0.022))
    : (nearSingularRealistic ? Math.max(0.0009, absDetPre * 0.12) : 0.015);
  const lambdaHigh = singularityMode === 'DAMPED_SAFE'
    ? Math.max(0.09, lambdaLow * 1.6)
    : (nearSingularRealistic ? Math.max(0.004, absDetPre * 0.35) : 0.06);

  for (let iter = 0; iter < MAX_ITER; iter++) {
    robot.root.updateMatrixWorld(true);
    desc.tcpMarker.getWorldPosition(pCur);
    desc.tcpMarker.getWorldQuaternion(qCur);

    const ep = new THREE.Vector3().subVectors(pTarget, pCur);
    const ew = quatErrorToAxisAngle(qTarget, qCur);

    if (ep.length() < 1e-5 && ew.length() < 1e-4) {
      break;
    }

    const J = Array.from({ length: 6 }, () => new Array(6).fill(0));
    for (let j = 0; j < 6; j++) {
      const grp = desc.groups[j];
      grp.getWorldPosition(pJoint);
      rMat.setFromMatrix4(grp.matrixWorld);
      wAxis.copy(desc.localAxes[j]).applyMatrix3(rMat).normalize();

      diffVec.subVectors(pCur, pJoint);
      crossVec.crossVectors(wAxis, diffVec);

      J[0][j] = crossVec.x;
      J[1][j] = crossVec.y;
      J[2][j] = crossVec.z;
      J[3][j] = wAxis.x;
      J[4][j] = wAxis.y;
      J[5][j] = wAxis.z;
    }

    const solveDLS = (lambda) => {
      const A = Array.from({ length: 6 }, () => new Array(6).fill(0));
      const lamSq = lambda * lambda;
      for (let r = 0; r < 6; r++) {
        for (let c = 0; c < 6; c++) {
          let s = 0;
          for (let k = 0; k < 6; k++) s += J[r][k] * J[c][k];
          if (r === c) s += lamSq;
          A[r][c] = s;
        }
      }
      const errVec = [ep.x, ep.y, ep.z, ew.x, ew.y, ew.z];
      return solveLinear6x6(A, errVec);
    };

    let xSol = solveDLS(lambdaLow);
    if (!xSol) xSol = solveDLS(lambdaHigh);
    if (!xSol) break;

    for (let j = 0; j < 6; j++) {
      let dqRad = 0;
      for (let r = 0; r < 6; r++) dqRad += J[r][j] * xSol[r];
      dqRad = THREE.MathUtils.clamp(dqRad, -MAX_STEP_RAD, MAX_STEP_RAD);

      const key = keys[j];
      workAngles[key] += THREE.MathUtils.radToDeg(dqRad);
      const lim = desc.jointLimits[key];
      if (lim) {
        workAngles[key] = THREE.MathUtils.clamp(workAngles[key], lim.min, lim.max);
      }
    }

    applyAngles(workAngles);
  }

  // Inject authentic singularity velocity-ripple shudder when fighting det(J) -> 0 in REALISTIC_JERK mode
  if (inActiveJerkZone) {
    const phaseSign = ((options.jerkPhase ?? 1) >= 0) ? 1 : -1;
    const severityFactor = THREE.MathUtils.clamp((0.042 - absDetPre) / 0.042, 0.28, 1.0);
    const shudderDeg = (1.8 + 4.4 * severityFactor) * phaseSign;
    if (wristNear || (singularJointIndices.includes(3) && singularJointIndices.includes(5))) {
      workAngles[keys[3]] += shudderDeg;
      workAngles[keys[5]] -= shudderDeg * 1.15;
    } else if (shoulderNear || singularJointIndices.includes(0)) {
      workAngles[keys[0]] += shudderDeg * 1.25;
    } else {
      workAngles[keys[1]] += shudderDeg * 0.55;
      workAngles[keys[2]] -= shudderDeg * 0.85;
    }
    for (const k of keys) {
      const lim = desc.jointLimits[k];
      if (lim) workAngles[k] = THREE.MathUtils.clamp(workAngles[k], lim.min, lim.max);
    }
    applyAngles(workAngles);
  }

  // Final accuracy & limit-blocking verification
  robot.root.updateMatrixWorld(true);
  desc.tcpMarker.getWorldPosition(pCur);
  desc.tcpMarker.getWorldQuaternion(qCur);

  const posErrM = pCur.distanceTo(pTarget);
  const oriErrRad = quatErrorToAxisAngle(qTarget, qCur).length();

  const postJac = computeSerialGeometricJacobian(robot);
  const absDetPost = postJac ? postJac.absDetJ : absDetPre;
  const minAbsDet = Math.min(absDetPre, absDetPost);

  const deltasDeg = keys.map(k => workAngles[k] - origAngles[k]);
  let peakDeltaDeg = Math.max(...deltasDeg.map(Math.abs));
  const nominalRefDeg = Math.max(2.2, (isTranslation ? (stepM * 140) : stepDeg) * 1.4);
  let peakLoadPct = Math.min(999, Math.round((peakDeltaDeg / nominalRefDeg) * 100));
  const spikingJoints = keys
    .map((k, idx) => (Math.abs(deltasDeg[idx]) > nominalRefDeg * 1.15 ? k.toUpperCase() : null))
    .filter(Boolean);

  let isJerking = (singularityMode === 'REALISTIC_JERK') && (minAbsDet < 0.036 || peakLoadPct >= 145);
  let overloadTripped = (singularityMode === 'REALISTIC_JERK') && (
    (minAbsDet < 0.008 && peakLoadPct >= 165) ||
    peakLoadPct >= 260
  );

  let blockedByAccuracy = false;
  if (isTranslation && moveDirVec) {
    const progress = new THREE.Vector3().subVectors(pCur, p0).dot(moveDirVec) * dir;
    const minProgress = inActiveJerkZone ? 0.0 : Math.min(0.05 * stepM, 0.0002);
    const maxDrift = Math.max(stepM * (inActiveJerkZone ? 3.5 : 0.65), inActiveJerkZone ? 0.035 : 0.008);
    const maxOri = THREE.MathUtils.degToRad(inActiveJerkZone ? 22.0 : 5.0);
    if (progress < minProgress || posErrM > maxDrift || oriErrRad > maxOri) {
      blockedByAccuracy = true;
    }
  } else if (!isTranslation) {
    const oriProgress = quatErrorToAxisAngle(qCur, q0).length();
    const minOri = inActiveJerkZone ? 0.0 : THREE.MathUtils.degToRad(Math.min(0.05 * stepDeg, 0.05));
    const maxPosDrift = inActiveJerkZone ? 0.035 : 0.012;
    const maxOriErr = THREE.MathUtils.degToRad(inActiveJerkZone ? 22.0 : Math.max(stepDeg * 0.65, 3.0));
    if (oriProgress < minOri || posErrM > maxPosDrift || oriErrRad > maxOriErr) {
      blockedByAccuracy = true;
    }
  }

  if (blockedByAccuracy) {
    if (singularityMode === 'REALISTIC_JERK' && minAbsDet < 0.045) {
      // Apply a visible clamped jerk shudder on singular joints and report overload fault immediately
      const phaseSign = ((options.jerkPhase ?? 1) >= 0) ? 1 : -1;
      const failAngles = { ...origAngles };
      const jDeg = 3.5 * phaseSign;
      if (singularJointIndices.includes(3) && singularJointIndices.includes(5)) {
        failAngles[keys[3]] += jDeg;
        failAngles[keys[5]] -= jDeg;
      } else if (singularJointIndices.includes(0)) {
        failAngles[keys[0]] += jDeg;
      } else {
        failAngles[keys[1]] += jDeg * 0.5;
        failAngles[keys[2]] -= jDeg * 0.8;
      }
      for (const k of keys) {
        const lim = desc.jointLimits[k];
        if (lim) failAngles[k] = THREE.MathUtils.clamp(failAngles[k], lim.min, lim.max);
      }
      applyAngles(failAngles);
      const jFail = computeSerialGeometricJacobian(robot);
      peakLoadPct = Math.max(peakLoadPct, 320);
      isJerking = true;
      overloadTripped = true;
      const failBasis = getSerialFrameBasis(robot, coordMode, options.userFrame);
      return {
        success: true,
        tcpWorld: failBasis.origin.clone(),
        posErrMm: Number((posErrM * 1000).toFixed(3)),
        oriErrDeg: Number(THREE.MathUtils.radToDeg(oriErrRad).toFixed(3)),
        basis: failBasis,
        singularity: {
          bypassedInJoint: false,
          detJ: jFail ? jFail.detJ : 0,
          absDetJ: jFail ? jFail.absDetJ : minAbsDet,
          minAbsDet,
          peakLoadPct,
          peakDeltaDeg: Number(Math.max(peakDeltaDeg, 3.5).toFixed(2)),
          spikingJoints: spikingJoints.length > 0 ? spikingJoints : singularJointIndices.map(idx => keys[idx].toUpperCase()),
          isJerking,
          overloadTripped,
          dampedActive: false
        }
      };
    }

    applyAngles(origAngles);
    const isSingularNear = (minAbsDet < 0.055);
    return {
      success: false,
      reason: isSingularNear
        ? `Chạm điểm kỳ dị det(J)=${minAbsDet.toFixed(4)} trong hệ [${coordMode}]! Hãy chuyển sang [JOINT] để đi qua êm ái.`
        : `Không thể di chuyển thêm theo hệ [${coordMode}]: chạm giới hạn khớp hoặc điểm kỳ dị!`,
      basis: getSerialFrameBasis(robot, coordMode, options.userFrame),
      singularity: {
        bypassedInJoint: false,
        detJ: preJac ? preJac.detJ : 0,
        absDetJ: absDetPre,
        minAbsDet,
        peakLoadPct,
        peakDeltaDeg: Number(peakDeltaDeg.toFixed(2)),
        spikingJoints,
        isJerking: false,
        overloadTripped: false,
        dampedActive: singularityMode === 'DAMPED_SAFE' && minAbsDet < 0.055
      }
    };
  }

  const finalBasis = getSerialFrameBasis(robot, coordMode, options.userFrame);
  return {
    success: true,
    tcpWorld: pCur.clone(),
    posErrMm: Number((posErrM * 1000).toFixed(3)),
    oriErrDeg: Number(THREE.MathUtils.radToDeg(oriErrRad).toFixed(3)),
    basis: finalBasis,
    singularity: {
      bypassedInJoint: false,
      detJ: postJac ? postJac.detJ : 0,
      absDetJ: absDetPost,
      minAbsDet,
      peakLoadPct,
      peakDeltaDeg: Number(peakDeltaDeg.toFixed(2)),
      spikingJoints,
      isJerking,
      overloadTripped,
      dampedActive: (singularityMode === 'DAMPED_SAFE') && (minAbsDet < 0.055)
    }
  };
}

/**
 * Computes target pose & IK/FK solution for Delta 3-DOF / 4-DOF Robot in any coordinate mode:
 * 'BASE', 'JOINT', 'WORLD', 'TOOL', 'USER'
 */
export function computeDeltaJogTarget(deltaKin, currentPos, currentYawDeg, coordMode, axisIndex, dir, stepMm, stepDeg, userFrame = {}) {
  if (!deltaKin) {
    return { success: false, reason: 'Thiếu bộ giải động học Delta.' };
  }

  let nx = currentPos.x;
  let ny = currentPos.y;
  let nz = currentPos.z;
  let nyaw = currentYawDeg || 0;

  if (coordMode === 'JOINT') {
    const curIK = deltaKin.inverseKinematics(nx, ny, nz);
    const th = curIK.success
      ? [curIK.thetaDeg.theta1, curIK.thetaDeg.theta2, curIK.thetaDeg.theta3]
      : [0, 0, 0];

    if (axisIndex === 3) {
      nyaw = THREE.MathUtils.clamp(nyaw + dir * stepDeg, -180, 180);
      return {
        success: true,
        nextPos: { x: nx, y: ny, z: nz },
        nextYawDeg: Number(nyaw.toFixed(2)),
        nextAngles: { theta1: th[0], theta2: th[1], theta3: th[2] }
      };
    }

    const prevTh = th[axisIndex];
    th[axisIndex] = THREE.MathUtils.clamp(th[axisIndex] + dir * stepDeg, deltaKin.thetaMin, deltaKin.thetaMax);
    if (Math.abs(th[axisIndex] - prevTh) < 1e-5) {
      return {
        success: false,
        reason: `Động cơ M${axisIndex + 1} đã chạm giới hạn [${deltaKin.thetaMin}°, ${deltaKin.thetaMax}°].`
      };
    }

    const fk = deltaKin.forwardKinematics(th[0], th[1], th[2]);
    if (!fk.success) {
      return { success: false, reason: fk.message || 'Lỗi giải FK Delta.' };
    }
    const ws = deltaKin.checkWorkspace(fk.x, fk.y, fk.z);
    if (!ws.valid) {
      return { success: false, reason: `[CẢNH BÁO BIÊN AN TOÀN]: ${ws.reason}` };
    }

    return {
      success: true,
      nextPos: { x: fk.x, y: fk.y, z: fk.z },
      nextYawDeg: Number(nyaw.toFixed(2)),
      nextAngles: {
        theta1: Number(th[0].toFixed(2)),
        theta2: Number(th[1].toFixed(2)),
        theta3: Number(th[2].toFixed(2))
      }
    };
  }

  // Axis 3 is always 4th-axis Yaw rotation (θ4)
  if (axisIndex === 3) {
    nyaw = THREE.MathUtils.clamp(nyaw + dir * stepDeg, -180, 180);
    const ik = deltaKin.inverseKinematics(nx, ny, nz);
    return {
      success: true,
      nextPos: { x: nx, y: ny, z: nz },
      nextYawDeg: Number(nyaw.toFixed(2)),
      nextAngles: ik.thetaDeg
    };
  }

  const d = stepMm * dir;
  if (coordMode === 'BASE') {
    if (axisIndex === 0) nx += d;
    else if (axisIndex === 1) ny += d;
    else if (axisIndex === 2) nz += d;
  } else if (coordMode === 'WORLD') {
    // World X -> Delta X, World Y (Up) -> Delta Z, World Z (Depth) -> Delta Y
    if (axisIndex === 0) nx += d;
    else if (axisIndex === 1) nz += d;
    else if (axisIndex === 2) ny += d;
  } else if (coordMode === 'TOOL') {
    const rad = THREE.MathUtils.degToRad(nyaw);
    const c = Math.cos(rad);
    const s = Math.sin(rad);
    if (axisIndex === 0) {
      nx += c * d;
      ny += -s * d;
    } else if (axisIndex === 1) {
      nx += s * d;
      ny += c * d;
    } else if (axisIndex === 2) {
      // +Zt plunges downward out of suction cup (-Z in Delta)
      nz -= d;
    }
  } else if (coordMode === 'USER') {
    const mUser = getUserRotationMatrix(userFrame);
    const cols = [
      new THREE.Vector3(1, 0, 0).applyMatrix4(mUser).normalize(),
      new THREE.Vector3(0, 1, 0).applyMatrix4(mUser).normalize(),
      new THREE.Vector3(0, 0, 1).applyMatrix4(mUser).normalize()
    ];
    const vec = cols[axisIndex];
    nx += vec.x * d;
    ny += vec.y * d;
    nz += vec.z * d;
  }

  const ws = deltaKin.checkWorkspace(nx, ny, nz);
  if (!ws.valid) {
    return { success: false, reason: `[CẢNH BÁO BIÊN AN TOÀN]: ${ws.reason}` };
  }

  const ik = deltaKin.inverseKinematics(nx, ny, nz);
  if (!ik.success || !ik.inLimits) {
    return { success: false, reason: `[LỖI ĐỘNG HỌC]: ${ik.message}` };
  }

  return {
    success: true,
    nextPos: { x: Number(nx.toFixed(2)), y: Number(ny.toFixed(2)), z: Number(nz.toFixed(2)) },
    nextYawDeg: Number(nyaw.toFixed(2)),
    nextAngles: ik.thetaDeg
  };
}

/**
 * Live 3D Coordinate Frame Gizmo (X=Red, Y=Green, Z=Blue + Tip Labels + Active Mode Badge)
 */
export class ActiveCoordFrameGizmo {
  constructor(scene, options = {}) {
    this.scene = scene;
    this.length = options.length ?? 0.34;
    this.labelPrefix = options.labelPrefix || '';

    this.root = new THREE.Group();
    this.root.name = `ActiveCoordGizmo_${this.labelPrefix || 'Robot'}`;
    this.root.visible = false;

    this.axisGroups = [];
    this.axisTipSprites = [];
    this._currentLabels = ['', '', ''];
    this._currentBadgeText = '';

    this._buildGeometry();
    if (this.scene) {
      this.scene.add(this.root);
    }
  }

  _createTextSprite(text, textColor = '#ffffff', bgColor = 'rgba(15, 23, 42, 0.88)', borderColor = '#38bdf8', width = 256, height = 64) {
    const canvas = document.createElement('canvas');
    canvas.width = width;
    canvas.height = height;
    const texture = new THREE.CanvasTexture(canvas);
    const mat = new THREE.SpriteMaterial({
      map: texture,
      depthTest: false,
      transparent: true
    });
    const sprite = new THREE.Sprite(mat);
    sprite.renderOrder = 1008;
    sprite.userData = { canvas, texture, textColor, bgColor, borderColor };
    this._drawTextOnSprite(sprite, text);
    return sprite;
  }

  _drawTextOnSprite(sprite, text, borderColorOverride = null) {
    const { canvas, texture, textColor, bgColor, borderColor } = sprite.userData;
    const ctx = canvas.getContext('2d');
    const w = canvas.width;
    const h = canvas.height;
    ctx.clearRect(0, 0, w, h);

    ctx.fillStyle = bgColor;
    ctx.strokeStyle = borderColorOverride || borderColor;
    ctx.lineWidth = 3;
    ctx.beginPath();
    ctx.roundRect(4, 4, w - 8, h - 8, 10);
    ctx.fill();
    ctx.stroke();

    ctx.font = `bold ${w <= 96 ? 32 : 24}px "JetBrains Mono", Consolas, monospace`;
    ctx.fillStyle = textColor;
    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';
    ctx.fillText(text, w / 2, h / 2);

    texture.needsUpdate = true;
  }

  _buildGeometry() {
    const colors = [0xef4444, 0x22c55e, 0x3b82f6]; // X=Red, Y=Green, Z=Blue
    const hexStrings = ['#fca5a5', '#86efac', '#93c5fd'];
    const borderStrings = ['#ef4444', '#22c55e', '#3b82f6'];
    const defaultLabels = ['X', 'Y', 'Z'];

    const shaftLen = this.length * 0.78;
    const coneLen = this.length * 0.22;
    const shaftRadius = Math.max(0.005, this.length * 0.018);
    const coneRadius = shaftRadius * 2.5;

    // Origin glowing sphere
    const originGeo = new THREE.SphereGeometry(Math.max(0.014, shaftRadius * 2.2), 16, 16);
    const originMat = new THREE.MeshBasicMaterial({
      color: 0xf8fafc,
      depthTest: false,
      transparent: true,
      opacity: 0.95
    });
    this.originSphere = new THREE.Mesh(originGeo, originMat);
    this.originSphere.renderOrder = 1006;
    this.root.add(this.originSphere);

    for (let i = 0; i < 3; i++) {
      const axisGrp = new THREE.Group();
      const mat = new THREE.MeshBasicMaterial({
        color: colors[i],
        depthTest: false,
        transparent: true,
        opacity: 0.95
      });

      const shaftGeo = new THREE.CylinderGeometry(shaftRadius, shaftRadius, shaftLen, 12);
      shaftGeo.translate(0, shaftLen / 2, 0);
      const shaft = new THREE.Mesh(shaftGeo, mat);
      shaft.renderOrder = 1005;

      const coneGeo = new THREE.ConeGeometry(coneRadius, coneLen, 14);
      coneGeo.translate(0, shaftLen + coneLen / 2, 0);
      const cone = new THREE.Mesh(coneGeo, mat);
      cone.renderOrder = 1005;

      axisGrp.add(shaft, cone);
      this.root.add(axisGrp);
      this.axisGroups.push(axisGrp);

      const tipSprite = this._createTextSprite(defaultLabels[i], hexStrings[i], 'rgba(9, 13, 22, 0.9)', borderStrings[i], 96, 56);
      tipSprite.scale.set(0.11, 0.065, 1);
      this.root.add(tipSprite);
      this.axisTipSprites.push(tipSprite);
    }

    // Floating Frame Mode Badge
    this.badgeSprite = this._createTextSprite('WORLD', '#facc15', 'rgba(15, 23, 42, 0.92)', '#38bdf8', 256, 56);
    this.badgeSprite.scale.set(0.32, 0.072, 1);
    this.root.add(this.badgeSprite);

    // Subtle Golden Ring for JOINT mode highlight
    const ringGeo = new THREE.TorusGeometry(this.length * 0.28, shaftRadius * 0.9, 10, 32);
    const ringMat = new THREE.MeshBasicMaterial({
      color: 0xfacc15,
      depthTest: false,
      transparent: true,
      opacity: 0.9
    });
    this.jointRing = new THREE.Mesh(ringGeo, ringMat);
    this.jointRing.renderOrder = 1007;
    this.jointRing.visible = false;
    this.root.add(this.jointRing);
  }

  setVisible(visible) {
    this.root.visible = Boolean(visible);
  }

  updateFromBasis(basis, modeName = 'WORLD') {
    if (!basis) return;

    this.root.position.copy(basis.origin);
    this.jointRing.visible = false;

    const dirs = [basis.ex, basis.ey, basis.ez];
    const up = new THREE.Vector3(0, 1, 0);

    for (let i = 0; i < 3; i++) {
      const dir = dirs[i].clone().normalize();
      const quat = new THREE.Quaternion().setFromUnitVectors(up, dir);
      this.axisGroups[i].quaternion.copy(quat);

      this.axisTipSprites[i].position.copy(dir).multiplyScalar(this.length + 0.06);
      const lbl = (basis.labels && basis.labels[i]) ? basis.labels[i] : ['X', 'Y', 'Z'][i];
      if (this._currentLabels[i] !== lbl) {
        this._currentLabels[i] = lbl;
        this._drawTextOnSprite(this.axisTipSprites[i], lbl);
      }
    }

    const badgeText = basis.title || modeName;
    const meta = COORD_META[modeName];
    const borderCol = meta ? meta.color : '#38bdf8';
    this.badgeSprite.position.set(0, Math.max(0.14, this.length * 0.52), 0);
    if (this._currentBadgeText !== badgeText) {
      this._currentBadgeText = badgeText;
      this._drawTextOnSprite(this.badgeSprite, badgeText, borderCol);
    }
  }

  updateJointHighlight(worldPos, worldAxis, jointLabel = 'JOINT') {
    if (!worldPos || !worldAxis) return;
    this.root.position.copy(worldPos);
    this.jointRing.visible = true;
    const zAxis = new THREE.Vector3(0, 0, 1);
    const dir = worldAxis.clone().normalize();
    this.jointRing.quaternion.copy(new THREE.Quaternion().setFromUnitVectors(zAxis, dir));
    if (this._currentBadgeText !== jointLabel) {
      this._currentBadgeText = jointLabel;
      this._drawTextOnSprite(this.badgeSprite, jointLabel, '#38bdf8');
    }
    this.badgeSprite.position.set(0, Math.max(0.16, this.length * 0.55), 0);
  }

  dispose() {
    if (this.scene && this.root.parent) {
      this.scene.remove(this.root);
    }
    this.root.traverse((obj) => {
      if (obj.geometry) obj.geometry.dispose();
      if (obj.material) {
        if (obj.material.map) obj.material.map.dispose();
        obj.material.dispose();
      }
    });
  }
}
