import * as THREE from 'three';
import { GLTFLoader } from 'three/addons/loaders/GLTFLoader.js';
import { optimizeModelDrawCalls } from '../utils/SceneOptimizer.js?v=1.0';

/**
 * HeavyPalletizerRobot.js - Version 5.0 (Exact 3D Matrix Kinematics & Teaching Edition)
 * 
 * ROBOT PALLETIZER 6-DOF TẢI NẶNG CÔNG NGHIỆP (KUKA KR210 R2700-2 / GP180 SERIES)
 * 
 * Kiến trúc chuỗi động học 3D chuẩn xác tuyệt đối (0.0000m Sai số FK/IK):
 * - Gốc bệ Robot (Base): (-4.20m, 0.00m, -0.65m) nằm giữa cuối Băng tải 3 và vị trí đỗ AGV.
 * - Khâu 1 (J1 / S-Axis): Xoay quanh trục đứng +Y tại độ cao 0.45m.
 * - Khâu 2 (J2 / L-Axis): Tâm khớp vai tại độ cao d1 = 0.65m, quay quanh trục +Z. Cánh tay dưới dài a2 = 0.80m hướng dọc +Y.
 *   Tích hợp Xi-lanh thủy lực đối trọng (Hydraulic Counterbalance Cylinder) hoạt động theo góc vươn J2.
 * - Khâu 3 (J3 / U-Axis): Tâm khuỷu tay tại (0, 0.80m, 0), quay quanh trục +Z. Cánh tay trên vươn ngang dọc +X dài 0.70m.
 * - Khâu 4 (J4 / R-Axis): Tại (0.70m, 0, 0), xoay dọc cánh tay trên quanh trục +X, dài 0.15m (tổng d4 = 0.85m tới tâm cổ tay).
 * - Khâu 5 (J5 / B-Axis): Tâm cổ tay cầu tại (0.15m, 0, 0), quay quanh trục +Z.
 *   Khi J2 + J3 + J5 = -90° (tức B = -90° - (L + U)), cụm cổ tay luôn giữ phương thẳng đứng tuyệt đối so với mặt đất!
 * - Khâu 6 (J6 / T-Axis): Mặt bích công cụ tại (0, -0.14m, 0), xoay quanh trục đứng Y để định hướng thùng 0° hoặc 90°.
 * - Đầu gắp thùng tải nặng (Heavy Box Clamp & Vacuum End-Effector):
 *   + Khung chữ H thép đúc, 4 giác hút chân không silicone Ø65mm.
 *   + 2 má kẹp khí nén (Pneumatic Side Clamps) trượt đóng/mở thực tế ôm sát hai bên hông thùng carton (280mm).
 *   + Điểm TCP (tcpMarker) nằm tại mặt tiếp xúc đáy giác hút, cách tâm cổ tay J5 đúng d6 = 0.30m theo phương thẳng đứng -Y.
 * - Hỗ trợ hiển thị Hệ trục tọa độ DH {0}..{6} và Đường dọi tâm gắp xuống sàn (Floor Projection Drop Line) phục vụ học tập & Teaching.
 */

export class HeavyPalletizerRobot {
  constructor(options = {}) {
    this.app = options.app || null;
    this.factory = options.factory || null;

    // Vị trí đặt bệ đế robot trên mặt sàn nhà máy (tọa độ đối xứng giữa Pick X=-3.80 và AGV X=-5.20)
    this.basePosition = options.position || new THREE.Vector3(-4.50, 0, -0.65);

    // Thông số hình học Denavit-Hartenberg / Link Lengths khớp KUKA KR210 R2700-2 (scale 0.70x, mét)
    this.params = {
      d1: 0.6515, // Độ cao từ sàn tới tâm trục vai J2 (bệ 0.20m + vai KUKA 0.4515m)
      a1: 0.231,  // Độ lệch ngang cổ vai J1 -> J2 (0.33 * 0.70)
      a2: 0.805,  // Chiều dài cánh tay dưới (1.15 * 0.70 dọc trục +Y)
      d4x: 0.854, // Chiều dài cánh tay trên J3 -> J5 theo +X (1.22 * 0.70)
      d4y: 0.0805,// Độ lệch đứng cổ khuỷu J3 -> J4 theo +Y (0.115 * 0.70)
      d4: Math.hypot(0.854, 0.0805), // Chiều dài hữu hiệu khuỷu -> cổ tay (~0.8578m)
      phi: Math.atan2(0.0805, 0.854), // Góc lệch cố định cổ khuỷu (~5.385°)
      d6: 0.30    // Khoảng cách từ tâm cổ tay J5 xuống mặt giác hút TCP (0.1505 + 0.0095 + 0.14)
    };

    // Tư thế Home Standby chuẩn: hướng thẳng về giữa Băng tải 3 và xe AGV (J1 = 90°)
    this.homeAngles = {
      j1: 90.0,
      j2: 0.0,
      j3: -25.39,
      j4: 0.0,
      j5: -64.61,
      j6: -90.0
    };

    // Góc khớp hiện tại (Degrees): J1(S), J2(L), J3(U), J4(R), J5(B), J6(T)
    this.angles = { ...this.homeAngles };

    // Giới hạn an toàn của từng trục khớp
    this.jointLimits = {
      j1: { min: -180, max: 180 },
      j2: { min: -65,  max: 75 },
      j3: { min: -110, max: 85 },
      j4: { min: -180, max: 180 },
      j5: { min: -125, max: 125 },
      j6: { min: -360, max: 360 }
    };

    // Tỉ lệ xung encoder chuẩn công nghiệp Yaskawa (pls/deg)
    this.pulseRatios = {
      j1: 1420.5,
      j2: 1420.5,
      j3: 1137.8,
      j4: 680.2,
      j5: 680.2,
      j6: 512.0
    };

    // Trạng thái máy trạng thái gắp thả (Pick & Place FSM)
    // 'IDLE' | 'APPROACH_PICK' | 'LOWER_PICK' | 'CLAMPING' | 'LIFT_BOX' | 'SWING_TO_AGV' | 'LOWER_PLACE' | 'RELEASING' | 'RETRACT'
    this.state = 'IDLE';
    this.stateTimer = 0;
    this.currentCycle = null;

    // Cơ cấu chấp hành đầu gắp (Vacuum & Pneumatic Side Clamps)
    this.vacuumActive = false;
    this.vacuumPressureKPa = 0.0;
    this.clampCurrentOffset = 0.195; // 0.195m = Mở rộng (390mm); 0.142m = Kẹp khít hông thùng carton (284mm)
    this.clampTargetOffset = 0.195;

    // Thùng carton đang được giữ trong đầu gắp
    this.heldBox = null;

    // Trạng thái hiển thị khung tọa độ DH & đường dọi phục vụ học tập
    this.dhVisible = false;
    this.dhHelpers = [];

    // Root Group
    this.root = new THREE.Group();
    this.root.name = "KUKA_KR210_HeavyPalletizerRobot_6DOF";
    this.root.position.copy(this.basePosition);
    this._gltfLoader = new GLTFLoader();

    this.initMaterials();
    this.buildRobotAssembly();
    this.buildDHFrames();
    this.buildFloorDropLine();
    this.setDHVisible(false);

    // Đưa về tư thế Standby chuẩn xác
    this.standbyWorldPos = new THREE.Vector3(-3.95, 1.22, -1.25);
    const homeIK = this.solveIK(this.standbyWorldPos, 0);
    if (homeIK) {
      this.setJointAngles(homeIK.j1, homeIK.j2, homeIK.j3, homeIK.j4, homeIK.j5, homeIK.j6);
    } else {
      this.updateJoints();
    }
  }

  initMaterials() {
    // Cam KUKA QUANTEC chính hãng (KUKA Orange)
    this.matKukaOrange = new THREE.MeshStandardMaterial({
      color: 0xf55008,
      roughness: 0.30,
      metalness: 0.22
    });
    this.matYaskawaBlue = this.matKukaOrange;

    // Thép đúc sần xám đen (Cast Iron)
    this.matCastIron = new THREE.MeshStandardMaterial({
      color: 0x1e293b,
      roughness: 0.60,
      metalness: 0.55
    });

    // Thép gia công cơ khí & ổ bi
    this.matMachinedSteel = new THREE.MeshStandardMaterial({
      color: 0x94a3b8,
      roughness: 0.22,
      metalness: 0.85
    });

    // Trục xi lanh & mặt bích mạ Crôm
    this.matChrome = new THREE.MeshStandardMaterial({
      color: 0xf8fafc,
      roughness: 0.12,
      metalness: 0.95
    });

    // Vàng an toàn công nghiệp
    this.matSafetyYellow = new THREE.MeshStandardMaterial({
      color: 0xf59e0b,
      roughness: 0.32,
      metalness: 0.18
    });

    // Đệm cao su đen gân ma sát cao trên má kẹp
    this.matRubberGrip = new THREE.MeshStandardMaterial({
      color: 0x0f172a,
      roughness: 0.92,
      metalness: 0.05
    });

    // Giác hút chân không silicone xanh dương
    this.matSiliconeCup = new THREE.MeshStandardMaterial({
      color: 0x0284c7,
      roughness: 0.35,
      metalness: 0.10,
      transparent: true,
      opacity: 0.92
    });

    // Đèn LED báo áp suất chân không
    this.matVacLed = new THREE.MeshBasicMaterial({
      color: 0x475569
    });
  }

  createLabelSprite(text) {
    const canvas = document.createElement('canvas');
    canvas.width = 160;
    canvas.height = 64;
    const ctx = canvas.getContext('2d');

    ctx.fillStyle = 'rgba(15, 23, 42, 0.92)';
    ctx.strokeStyle = '#38bdf8';
    ctx.lineWidth = 3;
    ctx.beginPath();
    ctx.roundRect(6, 6, 148, 52, 10);
    ctx.fill();
    ctx.stroke();

    ctx.font = 'bold 24px "JetBrains Mono", Consolas, monospace';
    ctx.fillStyle = '#facc15';
    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';
    ctx.fillText(text, 80, 32);

    const texture = new THREE.CanvasTexture(canvas);
    const spriteMat = new THREE.SpriteMaterial({
      map: texture,
      depthTest: false,
      transparent: true
    });
    const sprite = new THREE.Sprite(spriteMat);
    sprite.scale.set(0.28, 0.12, 1);
    return sprite;
  }

  _loadGLBPart(url, targetGroup, fallbackGroup = null) {
    this._gltfLoader.load(
      url,
      (gltf) => {
        const model = gltf.scene;
        model.traverse((child) => {
          if (child.isMesh) {
            child.castShadow = true;
            child.receiveShadow = true;
          }
        });
        if (fallbackGroup) fallbackGroup.visible = false;
        optimizeModelDrawCalls(model);
        targetGroup.add(model);
        window.app?.markSceneDirty?.();
      },
      undefined,
      (err) => {
        console.warn(`[HeavyPalletizerRobot] Failed to load ${url}:`, err);
      }
    );
  }

  /**
   * Dựng mô hình cơ khí 3D KUKA KR210 R2700-2 phân cấp khớp 100% với ma trận Động học
   */
  buildRobotAssembly() {
    // =========================================================================
    // FRAME {0}: BỆ THÉP ĐẾ ĐỆM CAO 0.20m + CHÂN ĐẾ KUKA KR210
    // =========================================================================
    this.frame0 = new THREE.Group();
    this.frame0.name = "Frame0_PedestalBase";

    // Bản mã đế vuông 0.72m x 0.72m x 0.04m
    const basePlate = new THREE.Mesh(
      new THREE.BoxGeometry(0.72, 0.04, 0.72),
      this.matCastIron
    );
    basePlate.position.y = 0.02;
    basePlate.castShadow = true;
    basePlate.receiveShadow = true;
    this.frame0.add(basePlate);

    // 8 Bu-lông neo M30 mạ crôm
    const boltGeo = new THREE.CylinderGeometry(0.022, 0.022, 0.055, 12);
    const boltCoords = [
      [-0.30, -0.30], [0, -0.30], [0.30, -0.30],
      [-0.30,  0.30], [0,  0.30], [0.30,  0.30],
      [-0.30,  0.00], [0.30, 0.00]
    ];
    boltCoords.forEach(([bx, bz]) => {
      const bolt = new THREE.Mesh(boltGeo, this.matChrome);
      bolt.position.set(bx, 0.045, bz);
      this.frame0.add(bolt);
    });

    // Bệ trụ thép đúc nâng chân KUKA lên 0.20m
    const riserMesh = new THREE.Mesh(
      new THREE.CylinderGeometry(0.32, 0.35, 0.16, 28),
      this.matCastIron
    );
    riserMesh.position.y = 0.12;
    riserMesh.castShadow = true;
    riserMesh.receiveShadow = true;
    this.frame0.add(riserMesh);

    const kukaBaseMount = new THREE.Group();
    kukaBaseMount.position.set(0, 0.20, 0);
    this._loadGLBPart('assets/models/kuka_kr210_base.glb?v=1', kukaBaseMount);
    this.frame0.add(kukaBaseMount);
    this.root.add(this.frame0);

    // =========================================================================
    // FRAME {1}: KHÂU 1 - MÂM XOAY KUKA (J1 / A1 quanh trục đứng +Y)
    // Đặt tại y = 0.45m
    // =========================================================================
    this.j1Group = new THREE.Group();
    this.j1Group.name = "J1_S_Turret";
    this.j1Group.position.set(0, 0.45, 0);
    this._loadGLBPart('assets/models/kuka_kr210_j1.glb?v=1', this.j1Group);
    this.root.add(this.j1Group);

    // =========================================================================
    // FRAME {2}: KHÂU 2 - CÁNH TAY DƯỚI KUKA (J2 / A2 quanh trục +Z)
    // Đặt tại (0.231, 0.2015, 0) trong j1Group -> d1 = 0.6515m, a1 = 0.231m
    // =========================================================================
    const a2 = this.params.a2; // 0.805m
    this.j2Group = new THREE.Group();
    this.j2Group.name = "J2_L_LowerArm";
    this.j2Group.position.set(this.params.a1, 0.2015, 0);
    this._loadGLBPart('assets/models/kuka_kr210_j2.glb?v=1', this.j2Group);
    this.cbPiston = null;
    this.j1Group.add(this.j2Group);

    // =========================================================================
    // FRAME {3}: KHÂU 3 - KHUỶU TAY & ĐỐI TRỌNG KUKA (J3 / A3 quanh trục +Z)
    // Đặt tại (0, a2 = 0.805m, 0) trong j2Group
    // =========================================================================
    this.j3Group = new THREE.Group();
    this.j3Group.name = "J3_U_UpperArm";
    this.j3Group.position.set(0, a2, 0);
    this._loadGLBPart('assets/models/kuka_kr210_j3.glb?v=1', this.j3Group);
    this.j2Group.add(this.j3Group);

    // =========================================================================
    // FRAME {4}: KHÂU 4 - TRỤC XOAY CÁNH TAY TRÊN KUKA (J4 / A4 quanh trục +X)
    // Đặt tại (0.704, 0.0805, 0) trong j3Group (khớp độ lệch khuỷu KUKA)
    // =========================================================================
    this.j4Group = new THREE.Group();
    this.j4Group.name = "J4_R_ForearmRoll";
    this.j4Group.position.set(0.704, this.params.d4y, 0);
    this._loadGLBPart('assets/models/kuka_kr210_j4.glb?v=1', this.j4Group);
    this.j3Group.add(this.j4Group);

    // =========================================================================
    // FRAME {5}: KHÂU 5 - CỔ TAY CẦU KUKA (J5 / A5 quanh trục +Z)
    // Đặt tại (0.150, 0, 0) trong j4Group -> (0.854, 0.0805, 0) từ J3
    // =========================================================================
    this.j5Group = new THREE.Group();
    this.j5Group.name = "J5_B_WristPitch";
    this.j5Group.position.set(0.150, 0, 0);
    this._loadGLBPart('assets/models/kuka_kr210_j5.glb?v=1', this.j5Group);
    this.j4Group.add(this.j5Group);

    // =========================================================================
    // FRAME {6}: KHÂU 6 - MẶT BÍCH KUKA (J6 / A6 quanh trục +X)
    // Đặt tại (0.1505, 0, 0) trong j5Group (0.215 * 0.70)
    // =========================================================================
    this.j6Group = new THREE.Group();
    this.j6Group.name = "J6_T_ToolFlange";
    this.j6Group.position.set(0.1505, 0, 0);
    this._loadGLBPart('assets/models/kuka_kr210_j6.glb?v=1', this.j6Group);

    // =========================================================================
    // ĐẦU CÔNG TÁC CHUYÊN DỤNG GẮP THÙNG (HEAVY BOX CLAMP & VACUUM GRIPPER)
    // Gắn vuông góc (+90° quanh Z) vào mặt bích KUKA để khi J2+J3+J5 = -90° đầu gắp chúc thẳng xuống -Y
    // =========================================================================
    this.gripperAssembly = new THREE.Group();
    this.gripperAssembly.name = "HeavyBoxClamp_VacuumGripper";
    this.gripperAssembly.position.set(0.0095, 0, 0);
    this.gripperAssembly.rotation.z = Math.PI / 2;

    // Fallback hình khối đơn giản khi chưa load xong kuka_palletizer_eoat.glb
    const eoatFallback = new THREE.Group();
    eoatFallback.name = "KUKA_EOAT_Fallback";
    this.gripperAssembly.add(eoatFallback);

    // Khung dầm thép chữ H (H-Frame Manifold) ôm vừa vặn nóc thùng carton (0.28m x 0.24m)
    const hBeamCenter = new THREE.Mesh(
      new THREE.BoxGeometry(0.42, 0.036, 0.09),
      this.matCastIron
    );
    hBeamCenter.position.set(0, -0.025, 0);
    eoatFallback.add(hBeamCenter);

    for (const sx of [-0.15, 0.15]) {
      const crossArm = new THREE.Mesh(
        new THREE.BoxGeometry(0.045, 0.032, 0.28),
        this.matCastIron
      );
      crossArm.position.set(sx, -0.025, 0);
      eoatFallback.add(crossArm);
    }

    // 2 Thanh trượt dẫn hướng mạ crôm cho má kẹp khí nén
    for (const sz of [-0.08, 0.08]) {
      const guideRod = new THREE.Mesh(
        new THREE.CylinderGeometry(0.010, 0.010, 0.44, 12),
        this.matChrome
      );
      guideRod.rotateZ(Math.PI / 2);
      guideRod.position.set(0, -0.015, sz);
      eoatFallback.add(guideRod);
    }

    // Hộp van chân không & Đèn LED báo áp suất hút (giữ live this.vacLedMesh)
    const vacManifold = new THREE.Mesh(
      new THREE.BoxGeometry(0.12, 0.05, 0.09),
      this.matYaskawaBlue
    );
    vacManifold.position.set(0, 0.015, 0);
    eoatFallback.add(vacManifold);

    this.vacLedMesh = new THREE.Mesh(
      new THREE.SphereGeometry(0.013, 14, 14),
      this.matVacLed
    );
    this.vacLedMesh.position.set(0, 0.022, 0.048);
    this.gripperAssembly.add(this.vacLedMesh);

    // 4 Giác hút chân không silicone lớn (Ø65mm) có ty lò xo giảm chấn
    // Đáy giác hút nằm đúng tại y = -0.14m trong gripperAssembly!
    const cupPositions = [
      [-0.09, -0.07],
      [ 0.09, -0.07],
      [-0.09,  0.07],
      [ 0.09,  0.07]
    ];
    cupPositions.forEach(([cx, cz]) => {
      const stem = new THREE.Mesh(
        new THREE.CylinderGeometry(0.009, 0.009, 0.08, 12),
        this.matChrome
      );
      stem.position.set(cx, -0.075, cz);

      const bellowsCup = new THREE.Mesh(
        new THREE.CylinderGeometry(0.018, 0.036, 0.036, 18),
        this.matSiliconeCup
      );
      bellowsCup.position.set(cx, -0.122, cz);
      eoatFallback.add(stem, bellowsCup);
    });

    // Tải đầu gắp Palletizer chi tiết cao từ Blender & CAD (.glb)
    this._loadGLBPart('assets/models/kuka_palletizer_eoat.glb?v=1.0', this.gripperAssembly, eoatFallback);

    // HAI MÁ KẸP KHÍ NÉN ÔM SÁT HAI BÊN HÔNG THÙNG CARTON (Side Clamps) - giữ sống chuyển động trượt
    // Dịch chuyển dọc trục X local để ép sát vào 2 mặt bên của thùng (rộng 0.28m)
    this.leftClamp = new THREE.Group();
    this.rightClamp = new THREE.Group();

    const clampPlateGeo = new THREE.BoxGeometry(0.020, 0.16, 0.22);
    const clampRibGeo = new THREE.BoxGeometry(0.010, 0.14, 0.024);
    const clampGuideBlockGeo = new THREE.BoxGeometry(0.032, 0.055, 0.18);
    const rubberPadGeo = new THREE.BoxGeometry(0.008, 0.14, 0.20);

    const leftPlate = new THREE.Mesh(clampPlateGeo, this.matSafetyYellow);
    const leftBlock = new THREE.Mesh(clampGuideBlockGeo, this.matCastIron);
    leftBlock.position.set(0.0, 0.095, 0);
    const leftRib = new THREE.Mesh(clampRibGeo, this.matCastIron);
    leftRib.position.set(-0.012, 0, 0);
    const leftPad = new THREE.Mesh(rubberPadGeo, this.matRubberGrip);
    leftPad.position.x = 0.013;
    this.leftClamp.add(leftPlate, leftBlock, leftRib, leftPad);
    this.leftClamp.position.set(-this.clampCurrentOffset, -0.16, 0);

    const rightPlate = new THREE.Mesh(clampPlateGeo, this.matSafetyYellow);
    const rightBlock = new THREE.Mesh(clampGuideBlockGeo, this.matCastIron);
    rightBlock.position.set(0.0, 0.095, 0);
    const rightRib = new THREE.Mesh(clampRibGeo, this.matCastIron);
    rightRib.position.set(0.012, 0, 0);
    const rightPad = new THREE.Mesh(rubberPadGeo, this.matRubberGrip);
    rightPad.position.x = -0.013;
    this.rightClamp.add(rightPlate, rightBlock, rightRib, rightPad);
    this.rightClamp.position.set(this.clampCurrentOffset, -0.16, 0);

    this.gripperAssembly.add(this.leftClamp, this.rightClamp);

    // Điểm chuẩn Tool Center Point (TCP):
    // Nằm tại (0, -0.14m, 0) trong gripperAssembly
    // Tổng khoảng cách từ tâm cổ tay j5Group xuống TCP: 0.14 + 0.02 + 0.14 = 0.30m (d6 = 0.30m)!
    this.tcpMarker = new THREE.Group();
    this.tcpMarker.name = "Palletizer_TCP_Marker";
    this.tcpMarker.position.set(0, -0.14, 0);
    this.gripperAssembly.add(this.tcpMarker);

    this.j6Group.add(this.gripperAssembly);
    this.j5Group.add(this.j6Group);
  }

  /**
   * Dựng các hệ trục tọa độ Denavit-Hartenberg {0}..{6} phục vụ học tập & Teaching
   */
  buildDHFrames() {
    this.dhFramesGroup = new THREE.Group();
    this.dhFramesGroup.name = "Palletizer_DHFrames";

    const frameDefs = [
      { parent: this.frame0,  name: "{0}", offset: new THREE.Vector3(0, 0.06, 0) },
      { parent: this.j1Group, name: "{1}", offset: new THREE.Vector3(0, 0.20, 0) },
      { parent: this.j2Group, name: "{2}", offset: new THREE.Vector3(0, 0, 0.22) },
      { parent: this.j3Group, name: "{3}", offset: new THREE.Vector3(0, 0, 0.18) },
      { parent: this.j4Group, name: "{4}", offset: new THREE.Vector3(0.08, 0.12, 0) },
      { parent: this.j5Group, name: "{5}", offset: new THREE.Vector3(0, 0, 0.14) },
      { parent: this.tcpMarker, name: "{6} TCP", offset: new THREE.Vector3(0, 0, 0) }
    ];

    frameDefs.forEach(def => {
      const frameObj = new THREE.Group();
      frameObj.position.copy(def.offset);

      const axes = new THREE.AxesHelper(0.24);
      axes.renderOrder = 999;
      axes.material.depthTest = false;
      frameObj.add(axes);

      const label = this.createLabelSprite(def.name);
      label.position.set(0.10, 0.10, 0.10);
      label.renderOrder = 1000;
      frameObj.add(label);

      def.parent.add(frameObj);
      this.dhHelpers.push(frameObj);
    });
  }

  /**
   * Dựng đường dọi thẳng đứng từ tâm hút TCP xuống mặt sàn (Floor Projection Drop Line)
   */
  buildFloorDropLine() {
    this.dropLineGroup = new THREE.Group();
    this.dropLineGroup.name = "Palletizer_FloorDropLine";

    this.dropLinePositions = new Float32Array(6);
    const lineGeo = new THREE.BufferGeometry();
    lineGeo.setAttribute('position', new THREE.BufferAttribute(this.dropLinePositions, 3));

    const lineMat = new THREE.LineDashedMaterial({
      color: 0x38bdf8,
      dashSize: 0.05,
      gapSize: 0.025,
      depthTest: false,
      transparent: true,
      opacity: 0.9
    });

    this.dropLine = new THREE.Line(lineGeo, lineMat);
    this.dropLine.renderOrder = 998;
    this.dropLineGroup.add(this.dropLine);

    const ringGeo = new THREE.RingGeometry(0.04, 0.065, 24);
    ringGeo.rotateX(-Math.PI / 2);
    const ringMat = new THREE.MeshBasicMaterial({
      color: 0x38bdf8,
      side: THREE.DoubleSide,
      depthTest: false
    });
    this.targetRing = new THREE.Mesh(ringGeo, ringMat);
    this.targetRing.renderOrder = 998;
    this.dropLineGroup.add(this.targetRing);

    this.root.add(this.dropLineGroup);
  }

  setDHVisible(visible) {
    this.dhVisible = !!visible;
    this.dhHelpers.forEach(h => { h.visible = this.dhVisible; });
    if (this.dropLineGroup) {
      this.dropLineGroup.visible = this.dhVisible;
    }
    if (this.dhVisible) {
      this.updateDropLine();
    }
  }

  updateDropLine() {
    if (!this.dhVisible || !this.tcpMarker || !this.dropLine) return;

    this.root.updateMatrixWorld(true);
    const tcpWorld = new THREE.Vector3();
    this.tcpMarker.getWorldPosition(tcpWorld);

    const localTop = this.dropLineGroup.worldToLocal(tcpWorld.clone());
    const floorWorld = new THREE.Vector3(tcpWorld.x, 0.01, tcpWorld.z);
    const localBottom = this.dropLineGroup.worldToLocal(floorWorld);

    const pos = this.dropLine.geometry.attributes.position.array;
    pos[0] = localTop.x;
    pos[1] = localTop.y;
    pos[2] = localTop.z;
    pos[3] = localBottom.x;
    pos[4] = localBottom.y;
    pos[5] = localBottom.z;
    this.dropLine.geometry.attributes.position.needsUpdate = true;
    this.dropLine.computeLineDistances();

    this.targetRing.position.set(localBottom.x, localBottom.y, localBottom.z);
  }

  getJointAngles() {
    return { ...this.angles };
  }

  /**
   * Đặt góc cho 6 trục khớp (Degrees)
   * Nếu j5Deg không truyền vào (null/undefined), tự động cân bằng cổ tay: j5 = -90 - (j2 + j3)
   */
  setJointAngles(j1Deg, j2Deg, j3Deg, j4Deg = 0, j5Deg = null, j6Deg = null) {
    if (j1Deg !== undefined && j1Deg !== null) {
      this.angles.j1 = THREE.MathUtils.clamp(j1Deg, this.jointLimits.j1.min, this.jointLimits.j1.max);
    }
    if (j2Deg !== undefined && j2Deg !== null) {
      this.angles.j2 = THREE.MathUtils.clamp(j2Deg, this.jointLimits.j2.min, this.jointLimits.j2.max);
    }
    if (j3Deg !== undefined && j3Deg !== null) {
      this.angles.j3 = THREE.MathUtils.clamp(j3Deg, this.jointLimits.j3.min, this.jointLimits.j3.max);
    }
    if (j4Deg !== undefined && j4Deg !== null) {
      this.angles.j4 = THREE.MathUtils.clamp(j4Deg, this.jointLimits.j4.min, this.jointLimits.j4.max);
    }

    if (j5Deg !== undefined && j5Deg !== null) {
      this.angles.j5 = THREE.MathUtils.clamp(j5Deg, this.jointLimits.j5.min, this.jointLimits.j5.max);
    } else {
      // Tự động giữ cổ tay phẳng song song mặt sàn
      this.angles.j5 = THREE.MathUtils.clamp(
        -90.0 - (this.angles.j2 + this.angles.j3),
        this.jointLimits.j5.min,
        this.jointLimits.j5.max
      );
    }

    if (j6Deg !== undefined && j6Deg !== null) {
      this.angles.j6 = THREE.MathUtils.clamp(j6Deg, this.jointLimits.j6.min, this.jointLimits.j6.max);
    }

    this.updateJoints();
  }

  updateJoints() {
    const rad1 = THREE.MathUtils.degToRad(this.angles.j1);
    const rad2 = THREE.MathUtils.degToRad(this.angles.j2);
    const rad3 = THREE.MathUtils.degToRad(this.angles.j3);
    const rad4 = THREE.MathUtils.degToRad(this.angles.j4);
    const rad5 = THREE.MathUtils.degToRad(this.angles.j5);
    const rad6 = THREE.MathUtils.degToRad(this.angles.j6);

    this.j1Group.rotation.y = rad1;
    this.j2Group.rotation.z = rad2;
    this.j3Group.rotation.z = rad3;
    this.j4Group.rotation.x = rad4;
    this.j5Group.rotation.z = rad5;
    // Khi l+u+b = -90°, +X của j6Group hướng thẳng xuống -Y, nên xoay -rad6 quanh +X tương đương +rad6 quanh +Y thế giới
    this.j6Group.rotation.x = -rad6;

    if (this.cbPiston) {
      this.cbPiston.position.y = this.params.a2 * (0.58 - Math.sin(rad2) * 0.14);
    }

    this.updateDropLine();
  }

  /**
   * Động học thuận (Forward Kinematics) trả về tọa độ thế giới chính xác của TCP
   */
  forwardKinematics(joints = this.angles) {
    const s = THREE.MathUtils.degToRad(joints.j1 ?? this.angles.j1);
    const l = THREE.MathUtils.degToRad(joints.j2 ?? this.angles.j2);
    const u = THREE.MathUtils.degToRad(joints.j3 ?? this.angles.j3);
    const b = THREE.MathUtils.degToRad(joints.j5 ?? this.angles.j5);
    const t = THREE.MathUtils.degToRad(joints.j6 ?? this.angles.j6);

    const { d1, a1, a2, d4, phi, d6 } = this.params;
    const lu = l + u;
    const lub = l + u + b;

    const r_W = a1 - a2 * Math.sin(l) + d4 * Math.cos(lu + phi);
    const y_W = d1 + a2 * Math.cos(l) + d4 * Math.sin(lu + phi);

    // Đầu gắp dọc +X của j5Group: hướng thẳng xuống -Y khi lub = -pi/2
    const r_tcp = r_W + d6 * Math.cos(lub);
    const y_tcp = y_W + d6 * Math.sin(lub);

    const wx = this.basePosition.x + r_tcp * Math.cos(s);
    const wy = this.basePosition.y + y_tcp;
    const wz = this.basePosition.z - r_tcp * Math.sin(s);

    const worldYawDeg = THREE.MathUtils.radToDeg(s + t);

    return {
      worldPos: new THREE.Vector3(wx, wy, wz),
      yawDeg: worldYawDeg
    };
  }

  /**
   * BỘ GIẢI ĐỘNG HỌC NGHỊCH GIẢI TÍCH CHUẨN XÁC 100% (0.0000m ERROR)
   * Khớp tuyệt đối với chuỗi KUKA KR210 R2700-2:
   * - j2Group tại (a1 = 0.231m, d1 = 0.6515m), cánh tay dưới a2 = 0.805m
   * - j3Group -> j5Group: d4 = 0.8578m với góc lệch cổ khuỷu phi = atan2(0.0805, 0.854)
   * - j5Group: b = -pi/2 - (l + u) -> đầu gắp chúc thẳng xuống -Y (d6 = 0.30m)
   * - j6Group xoay quanh +X (-rad6): t = targetYawDeg - s
   */
  solveIK(targetWorldPos, targetYawDeg = 0) {
    // Tự động chuyển đổi nếu góc truyền vào ở dạng Radians (ví dụ Math.PI / 2)
    if (Math.abs(targetYawDeg) < 3.2 && targetYawDeg !== 0) {
      targetYawDeg = THREE.MathUtils.radToDeg(targetYawDeg);
    }

    const dx = targetWorldPos.x - this.basePosition.x;
    const dy = targetWorldPos.y - this.basePosition.y;
    const dz = targetWorldPos.z - this.basePosition.z;

    const { d1, a1, a2, d4, phi, d6 } = this.params;

    // 1. Góc xoay mâm đế J1 (S-Axis) quanh trục +Y:
    const r_W = Math.hypot(dx, dz) - a1;
    const sRad = Math.atan2(-dz, dx);

    // 2. Tâm cổ tay J5 nằm thẳng đứng phía trên TCP một đoạn d6 = 0.30m:
    const y_W = dy + d6;
    const h_W = y_W - d1;

    // 3. Giải tam giác phẳng 2 khâu (a2, d4) tới tâm cổ tay (r_W, h_W):
    const D = Math.hypot(r_W, h_W);
    const maxReach = (a2 + d4) * 0.998;
    const minReach = Math.abs(a2 - d4) * 1.005;

    const D_clamped = THREE.MathUtils.clamp(D, minReach, maxReach);
    const scale = (D > maxReach && D > 1e-6) ? (maxReach / D) : 1.0;
    const r_eff = r_W * scale;
    const h_eff = h_W * scale;

    const cosBeta = THREE.MathUtils.clamp(
      (D_clamped * D_clamped - a2 * a2 - d4 * d4) / (2 * a2 * d4),
      -1.0,
      1.0
    );

    // Tư thế khuỷu tay nâng cao công nghiệp (Elbow-Up Configuration)
    const beta = -Math.acos(cosBeta);
    const alpha = Math.atan2(h_eff, r_eff) - Math.atan2(d4 * Math.sin(beta), a2 + d4 * Math.cos(beta));

    const lRad = alpha - Math.PI / 2;
    const uRad = beta + Math.PI / 2 - phi;
    const bRad = -Math.PI / 2 - (lRad + uRad); // Giữ cổ tay J5 chúc thẳng đứng xuống -Y (l + u + b = -90°)

    let j1Deg = THREE.MathUtils.radToDeg(sRad);
    let j2Deg = THREE.MathUtils.radToDeg(lRad);
    let j3Deg = THREE.MathUtils.radToDeg(uRad);
    let j4Deg = 0.0;
    let j5Deg = THREE.MathUtils.radToDeg(bRad);
    let j6Deg = targetYawDeg - j1Deg;

    while (j6Deg > 180) j6Deg -= 360;
    while (j6Deg < -180) j6Deg += 360;

    return {
      j1: j1Deg,
      j2: j2Deg,
      j3: j3Deg,
      j4: j4Deg,
      j5: j5Deg,
      j6: j6Deg
    };
  }

  /**
   * Bật/Tắt van hút chân không
   */
  setVacuum(active) {
    this.vacuumActive = !!active;
    this.vacuumPressureKPa = this.vacuumActive ? -82.0 : 0.0;
    if (this.vacLedMesh) {
      this.vacLedMesh.material.color.setHex(this.vacuumActive ? 0x22c55e : 0x475569);
    }
  }

  /**
   * Đóng/Mở 2 má kẹp khí nén ôm hông thùng carton
   * @param {boolean} clamped - true: khép sát hông thùng (0.142m); false: mở rộng (0.195m)
   */
  setClamps(clamped) {
    this.clampTargetOffset = clamped ? 0.142 : 0.195;
  }

  /**
   * Lấy tọa độ thế giới thực tế của điểm TCP (mặt đáy giác hút)
   */
  getCurrentTCPWorld() {
    this.root.updateMatrixWorld(true);
    const pos = new THREE.Vector3();
    if (this.tcpMarker) {
      this.tcpMarker.getWorldPosition(pos);
    } else {
      return this.forwardKinematics().worldPos;
    }
    return pos;
  }

  /**
   * Di chuyển robot tới tọa độ thế giới mục tiêu (Dùng cho nút FWD & Preset)
   */
  moveToWorldTarget(targetPos, targetYawDeg = 0) {
    const ik = this.solveIK(targetPos, targetYawDeg);
    if (ik) {
      this.setJointAngles(ik.j1, ik.j2, ik.j3, ik.j4, ik.j5, ik.j6);
      return true;
    }
    return false;
  }

  /**
   * Bắt đầu chu trình Gắp thùng carton đã đóng nắp (Sealed Box) tại cuối Băng tải 3 và xếp lên xe AGV
   * Chỉ thực hiện khi xe AGV đang đỗ chờ tại trạm!
   */
  startPickAndPlaceCycle(boxRecord, targetAgvSlot, targetYawDeg = 0, onPlacedCallback = null) {
    if (this.state !== 'IDLE') return false;
    if (!boxRecord || !boxRecord.mesh) return false;

    // Tự động nhận diện nếu góc truyền vào ở dạng Radians
    if (Math.abs(targetYawDeg) < 3.2 && targetYawDeg !== 0) {
      targetYawDeg = THREE.MathUtils.radToDeg(targetYawDeg);
    }

    // Lấy tọa độ thế giới thực tế của thùng carton đang dừng ở cuối Băng tải 3
    boxRecord.mesh.updateMatrixWorld(true);
    const boxWorldPos = new THREE.Vector3();
    boxRecord.mesh.getWorldPosition(boxWorldPos);

    // Tâm thùng ở Y = 0.80m (mặt băng tải 0.72m + nửa chiều cao thùng 0.08m)
    // Nóc thùng carton (nơi giác hút tiếp xúc trực tiếp) nằm tại boxWorldPos.y + 0.08m = 0.88m!
    const pickX = boxWorldPos.x;
    const pickTopY = boxWorldPos.y + 0.08;
    const pickZ = boxWorldPos.z;

    // Trên mặt Pallet AGV: targetAgvSlot là tọa độ tâm thùng tại ô đích
    // Do đó khi đặt thùng, mặt giác hút TCP sẽ hạ xuống đúng độ cao nóc thùng tại ô đích: targetAgvSlot.y + 0.08m!
    const placeX = targetAgvSlot.x;
    const placeTopY = targetAgvSlot.y + 0.08;
    const placeZ = targetAgvSlot.z;

    this.currentCycle = {
      boxRecord,
      boxMesh: boxRecord.mesh,
      targetSlot: targetAgvSlot.clone(),
      targetYaw: targetYawDeg,
      onPlaced: onPlacedCallback,

      startTCP:      this.getCurrentTCPWorld(),
      pickApproach:  new THREE.Vector3(pickX, pickTopY + 0.28, pickZ),
      pickTarget:    new THREE.Vector3(pickX, pickTopY, pickZ),
      liftTarget:    new THREE.Vector3(pickX, pickTopY + 0.36, pickZ),

      placeApproach: new THREE.Vector3(placeX, Math.max(placeTopY + 0.32, 1.15), placeZ),
      placeTarget:   new THREE.Vector3(placeX, placeTopY, placeZ),
      retractTarget: new THREE.Vector3(placeX, Math.max(placeTopY + 0.34, 1.20), placeZ)
    };

    this.state = 'APPROACH_PICK';
    this.stateTimer = 0;
    this.setClamps(false);
    this.setVacuum(false);

    return true;
  }

  /**
   * Kích hoạt Test gắp 1 thùng carton đã dán kín nắp từ cuối Băng tải 3 xếp lên AGV
   */
  testPickAndPlaceDemo(targetSlot, targetYaw = 0, onComplete = null) {
    if (!this.factory || this.state !== 'IDLE') return false;

    // Kiểm tra xem có thùng nào đang nằm sẵn ở cuối Băng tải 3 (X <= -3.70m) không
    let existingBoxIdx = -1;
    if (this.factory.cartonBoxes) {
      existingBoxIdx = this.factory.cartonBoxes.findIndex(b => b.full && b.mesh.position.x <= -3.65);
    }

    let boxRecord = null;
    if (existingBoxIdx !== -1) {
      boxRecord = this.factory.cartonBoxes[existingBoxIdx];
      this.factory.cartonBoxes.splice(existingBoxIdx, 1);
      boxRecord.mesh.position.set(-3.80, 0.72 + 0.08, -1.45);
    } else {
      const demoBoxMesh = this.factory.createSealedBoxMeshForAGV();
      demoBoxMesh.position.set(-3.80, 0.72 + 0.08, -1.45);
      this.factory.root.add(demoBoxMesh);
      boxRecord = {
        mesh: demoBoxMesh,
        boxId: `BOX-2026-${String(Math.floor(1000 + Math.random() * 9000))}`,
        full: true,
        sealed: true
      };
    }

    return this.startPickAndPlaceCycle(boxRecord, targetSlot, targetYaw, onComplete);
  }

  /**
   * Cập nhật chuyển động mỗi frame (60 FPS)
   */
  update(delta) {
    // 1. Nội suy chuyển động đóng/mở của 2 má kẹp khí nén
    if (Math.abs(this.clampCurrentOffset - this.clampTargetOffset) > 0.0005) {
      this.clampCurrentOffset = THREE.MathUtils.lerp(
        this.clampCurrentOffset,
        this.clampTargetOffset,
        Math.min(1.0, delta * 15.0)
      );
      if (this.leftClamp && this.rightClamp) {
        this.leftClamp.position.x = -this.clampCurrentOffset;
        this.rightClamp.position.x = this.clampCurrentOffset;
      }
    }

    if (this.state === 'IDLE') {
      return;
    }

    this.stateTimer += delta;
    const c = this.currentCycle;
    if (!c) {
      this.state = 'IDLE';
      return;
    }

    // BƯỚC 1: DI CHUYỂN TỚI PHÍA TRÊN NÓC THÙNG TẠI CUỐI BĂNG TẢI 3
    if (this.state === 'APPROACH_PICK') {
      const dur = 0.48;
      const t = Math.min(1.0, this.stateTimer / dur);
      const s = t * t * (3 - 2 * t);

      const currentPos = new THREE.Vector3().lerpVectors(c.startTCP, c.pickApproach, s);
      const ik = this.solveIK(currentPos, 0);
      if (ik) this.setJointAngles(ik.j1, ik.j2, ik.j3, ik.j4, ik.j5, ik.j6);

      if (t >= 1.0) {
        this.state = 'LOWER_PICK';
        this.stateTimer = 0;
      }

    // BƯỚC 2: HẠ THẲNG ĐỨNG XUỐNG ÁP SÁT MẶT NÓC THÙNG CARTON
    } else if (this.state === 'LOWER_PICK') {
      const dur = 0.35;
      const t = Math.min(1.0, this.stateTimer / dur);
      const s = t * t * (3 - 2 * t);

      const currentPos = new THREE.Vector3().lerpVectors(c.pickApproach, c.pickTarget, s);
      const ik = this.solveIK(currentPos, 0);
      if (ik) this.setJointAngles(ik.j1, ik.j2, ik.j3, ik.j4, ik.j5, ik.j6);

      if (t >= 1.0) {
        this.state = 'CLAMPING';
        this.stateTimer = 0;
        this.setVacuum(true); // Bật hút chân không (-82 kPa)
        this.setClamps(true); // Khép chặt 2 má kẹp khí nén vào hai bên hông thùng
      }

    // BƯỚC 3: KHÉP MÁ KẸP ÔM THÙNG & BẬT CHÂN KHÔNG (0.22s)
    } else if (this.state === 'CLAMPING') {
      if (this.stateTimer >= 0.22) {
        // Gắn thùng carton trực tiếp vào tcpMarker tại đúng tâm giác hút (0, -0.08, 0)
        // Đảm bảo thùng nằm khít 100% giữa 2 má kẹp và áp sát 4 giác hút, TUYỆT ĐỐI KHÔNG BAY LƠ LỬNG!
        if (c.boxMesh && this.tcpMarker) {
          this.tcpMarker.add(c.boxMesh);
          c.boxMesh.position.set(0, -0.08, 0);
          c.boxMesh.rotation.set(0, 0, 0);
          this.heldBox = c.boxMesh;
        }

        this.state = 'LIFT_BOX';
        this.stateTimer = 0;
      }

    // BƯỚC 4: NHẤC THẲNG ĐỨNG THÙNG LÊN CAO THOÁT THÀNH BĂNG TẢI 3
    } else if (this.state === 'LIFT_BOX') {
      const dur = 0.38;
      const t = Math.min(1.0, this.stateTimer / dur);
      const s = t * t * (3 - 2 * t);

      const currentPos = new THREE.Vector3().lerpVectors(c.pickTarget, c.liftTarget, s);
      const ik = this.solveIK(currentPos, 0);
      if (ik) this.setJointAngles(ik.j1, ik.j2, ik.j3, ik.j4, ik.j5, ik.j6);

      if (t >= 1.0) {
        this.state = 'SWING_TO_AGV';
        this.stateTimer = 0;
      }

    // BƯỚC 5: XOAY MÂM J1 SANG PHÍA XE AGV & XOAY TRỤC J6 ĐỊNH HƯỚNG THÙNG (0° HOẶC 90°)
    } else if (this.state === 'SWING_TO_AGV') {
      const dur = 0.65;
      const t = Math.min(1.0, this.stateTimer / dur);
      const s = t * t * (3 - 2 * t);

      const currentPos = new THREE.Vector3().lerpVectors(c.liftTarget, c.placeApproach, s);
      currentPos.y += Math.sin(t * Math.PI) * 0.08;

      const currentYaw = THREE.MathUtils.lerp(0, c.targetYaw, s);
      const ik = this.solveIK(currentPos, currentYaw);
      if (ik) this.setJointAngles(ik.j1, ik.j2, ik.j3, ik.j4, ik.j5, ik.j6);

      if (t >= 1.0) {
        this.state = 'LOWER_PLACE';
        this.stateTimer = 0;
      }

    // BƯỚC 6: HẠ THẲNG ĐỨNG ĐẶT THÙNG NGAY NGẮN VÀO Ô SLOT TRÊN PALLET AGV
    } else if (this.state === 'LOWER_PLACE') {
      const dur = 0.38;
      const t = Math.min(1.0, this.stateTimer / dur);
      const s = t * t * (3 - 2 * t);

      const currentPos = new THREE.Vector3().lerpVectors(c.placeApproach, c.placeTarget, s);
      const ik = this.solveIK(currentPos, c.targetYaw);
      if (ik) this.setJointAngles(ik.j1, ik.j2, ik.j3, ik.j4, ik.j5, ik.j6);

      if (t >= 1.0) {
        this.state = 'RELEASING';
        this.stateTimer = 0;
        this.setVacuum(false); // Ngắt chân không
        this.setClamps(false); // Mở 2 má kẹp khí nén
      }

    // BƯỚC 7: NHẢ THÙNG VÀ CHUYỂN QUYỀN SỞ HỮU MESH SANG PALLET XE AGV
    } else if (this.state === 'RELEASING') {
      if (this.stateTimer >= 0.18) {
        const placedMesh = this.heldBox;

        if (placedMesh && this.factory) {
          const targetParent = this.factory.agvPayloadGroup || this.factory.agvGroup;
          if (targetParent) {
            targetParent.attach(placedMesh);
          }
        }

        // Gọi callback onPlaced TRƯỚC khi xóa tham chiếu heldBox để AGVController nhận đúng thùng!
        if (c.onPlaced) {
          c.onPlaced(placedMesh);
        }

        this.heldBox = null;
        this.state = 'RETRACT';
        this.stateTimer = 0;
      }

    // BƯỚC 8: RÚT ĐẦU GẮP LÊN CAO VÀ TRỞ VỀ VỊ TRÍ CHỜ AN TOÀN (STANDBY)
    } else if (this.state === 'RETRACT') {
      const dur = 0.42;
      const t = Math.min(1.0, this.stateTimer / dur);
      const s = t * t * (3 - 2 * t);

      const currentPos = new THREE.Vector3().lerpVectors(c.placeTarget, this.standbyWorldPos, s);
      const currentYaw = THREE.MathUtils.lerp(c.targetYaw, 0, s);
      const ik = this.solveIK(currentPos, currentYaw);
      if (ik) this.setJointAngles(ik.j1, ik.j2, ik.j3, ik.j4, ik.j5, ik.j6);

      if (t >= 1.0) {
        this.state = 'IDLE';
        this.currentCycle = null;
      }
    }
  }

  /**
   * Reset trạng thái Robot Palletizer về tư thế Standby an toàn
   */
  reset() {
    if (this.heldBox && this.heldBox.parent) {
      this.heldBox.parent.remove(this.heldBox);
    }
    this.heldBox = null;
    this.state = 'IDLE';
    this.stateTimer = 0;
    this.currentCycle = null;
    this.setVacuum(false);
    this.setClamps(false);

    const homeIK = this.solveIK(this.standbyWorldPos, 0);
    if (homeIK) {
      this.setJointAngles(homeIK.j1, homeIK.j2, homeIK.j3, homeIK.j4, homeIK.j5, homeIK.j6);
    }
  }
}
