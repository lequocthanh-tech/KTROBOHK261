/**
 * PalletizerTeachPendantStation.js - Version 6.0 (Industrial Authentic YRC1000 Edition)
 * 
 * BỘ LẬP TRÌNH CẦM TAY & DẠY ĐIỂM ẢO CHO ROBOT PALLETIZER TẢI NẶNG (KUKA KR210 R2700-2 / GP180)
 * 
 * Các tính năng công nghiệp vượt trội chuẩn Yaskawa YRC1000:
 * 1. Thiết kế công thái học chuẩn Teach Pendant Yaskawa ngoài đời:
 *    - Thân máy đúc đen công nghiệp (#2b2d30), ốp góc cao su chống va đập màu vàng Yaskawa (#f59e0b).
 *    - Cụm công tắc chìa khóa Mode Switch 3 vị trí xoay [TEACH - PLAY - REMOTE] với animation xoay núm.
 *    - Cụm nút vòm công nghiệp: [START] phát sáng xanh, [HOLD] phát sáng cam, [SERVO ON READY] với vòng LED xanh.
 *    - Nút nấm Dừng Khẩn Cấp [EMERGENCY STOP] cơ khí (nhấn để ngắt toàn bộ nguồn, xoay mũi tên để reset).
 *    - Công tắc an toàn 3 nấc Deadman Switch (Enable Switch) ở mặt sau: 0: RELEASE, 1: LIGHT SQUEEZE, 2: TIGHT SQUEEZE.
 * 2. CƠ CHẾ JOG CHUYỂN ĐỘNG MƯỢT MÀ BẰNG NHẤN VÀ GIỮ CHUỘT TRÁI (PRESS & HOLD CONTINUOUS JOG):
 *    - Nhấn giữ chuột trái (mousedown/touchstart) vào các phím S-, S+, L-, L+, U-, U+, R-, R+, B-, B+, T-, T+
 *      hoặc X-, X+, Y-, Y+, Z-, Z+, Yaw-, Yaw+ -> Robot chuyển động liên tục, mượt mà 60 FPS không bị khựng giật.
 *    - Nhả chuột (mouseup/mouseleave/touchend) -> Robot dừng ngay lập tức tại vị trí chính xác.
 *    - Tự động bù góc cổ tay J5 khi Jog J2 hoặc J3 để mặt bàn kẹp luôn giữ phương nằm ngang song song mặt sàn.
 *    - Chế độ Jog Đề-các (Cartesian) mượt mà với Inverse Kinematics giải tích theo thời gian thực.
 *    - 4 cấp tốc độ: INCH (1%), LOW (5%), MED (25%), HIGH (100%) kèm phím tăng tốc [HIGH SPEED] (x2.5).
 * 3. BỘ SOẠN THẢO VÀ THỰC THI NGÔN NGỮ LẬP TRÌNH ROBOT INFORM III (JOB / PROJ):
 *    - Đầy đủ các tập lệnh chuẩn: MOVJ, MOVL, DOUT, DIN, WAIT, TIMER, PULSE, JUMP, NOP, END.
 *    - Quản lý đa Project: PALLETIZING_AGV_CELL, PALLET_LAYER_1, PALLET_LAYER_2, CYCLE_PICK_ONE.
 *    - Thao tác lệnh chuẩn công nghiệp: [INFORM LIST] tra cứu thư viện lệnh, [INSERT], [DELETE], [MODIFY].
 *    - Thực thi từng bước [FWD] / [BWD] và chạy tự động liên tục [START] trong chế độ PLAY.
 * 4. BỘ NHỚ BIẾN VỊ TRÍ TOÀN DIỆN (POSITION VARIABLES P000..P014):
 *    - Dạy điểm bằng cách bắt tư thế 3D hiện tại: [TEACH HIỆN TẠI] hoặc [MODIFY] + [ENTER].
 *    - Nhập số thủ công trực tiếp và di chuyển kiểm chứng bằng [FWD TỚI ĐIỂM NÀY].
 *    - Hiển thị theo định dạng ROBOT (mm, deg) và định dạng PULSE (xung Encoder 6 trục).
 * 5. BẢNG GIÁM SÁT & ĐIỀU KHIỂN DIGITAL I/O CHUYÊN DỤNG CHO TRẠM PALLETIZER & XE AGV:
 *    - Giác hút chân không (-82 kPa), 2 má kẹp khí nén (284mm kẹp / 390mm mở), cảm biến DI_15, cảm biến AGV.
 */

import * as THREE from 'three';
import {
  SERIAL_COORD_MODES,
  COORD_META,
  USER_FRAME_PRESETS,
  jogSerial6DOF,
  getSerialFrameBasis,
  getSerial6DOFDescriptor,
  ActiveCoordFrameGizmo
} from '../kinematics/CoordinateFrameEngine.js?v=1.1';

export class PalletizerTeachPendantStation {
  constructor(app, options = {}) {
    this.app = app;
    this._robot = app.heavyPalletizer || null;

    // Window Display & Docking State: 'docked' or 'floating'
    this.dockMode = options.dockMode || 'floating';
    this.isMinimized = false;
    this.windowPos = { x: null, y: null };
    this.isDragging = false;
    this.dragOffset = { x: 0, y: 0 };

    // Hardware & Safety States
    this.robotMode = 0; // 0 = TEACH, 1 = PLAY, 2 = REMOTE
    this.deadmanState = 1; // 0 = RELEASED (OFF), 1 = LIGHT SQUEEZE (ON - SAFE), 2 = TIGHT SQUEEZE (OFF - PANIC)
    this.servoReady = true;
    this.servoOn = true;
    this.eStop = false;
    this.startLit = false;
    this.holdLit = false;

    // Coordinate System: 'JOINT', 'WORLD', 'BASE', 'TOOL', 'CYL', 'USER'
    this.currentCoord = 'JOINT';
    this.showCoordGizmo = true;
    this.showCoordSelector = true;
    this.autoLevelJ5InJoint = true;
    this.userFrame = { yaw: 30, pitch: 0, roll: 0, preset: 'ROT30' };
    this.coordGizmo = (this.app && this.app.scene)
      ? new ActiveCoordFrameGizmo(this.app.scene, { length: 0.44, labelPrefix: 'PAL' })
      : null;

    // Jog Speeds (INCH, LOW, MED, HIGH)
    this.jogSpeedMode = 'MED';
    this.jogSpeeds = {
      INCH: { deg: 0.20, mm: 1.0, label: 'INCH (1%)', duration: 0.8 },
      LOW:  { deg: 0.60, mm: 3.5, label: 'LOW (5%)', duration: 0.5 },
      MED:  { deg: 1.80, mm: 10.0, label: 'MED (25%)', duration: 0.35 },
      HIGH: { deg: 4.50, mm: 25.0, label: 'HIGH (100%)', duration: 0.20 }
    };
    this.highSpeedActive = false;

    // Active Screen & Subtabs in Zone 4
    this.currentScreen = 'JOB'; // 'JOB', 'VARIABLE', 'INOUT', 'ROBOT', 'SYSTEM'
    this.jobSubtab = 'CONTENT'; // 'CONTENT', 'SELECT', 'CREATE'
    this.posVarFormat = 'ROBOT'; // 'ROBOT' vs 'PULSE'
    this.isRawCodeMode = false;
    this.isLcdExpanded = false;
    this.autoLiveLineIndex = -1;
    this.autoLiveLabel = '';

    // Continuous Jogging Loop State (Hold-to-Jog)
    this.activeJogInterval = null;
    this.activeJogKey = null;

    // Multi-Project / Job Database (Tập lệnh chuẩn công nghiệp INFORM III)
    this.currentJobName = 'PALLETIZING_AGV_CELL';
    this.currentLineIndex = 0;
    this.isRunningJob = false;
    this.isPaused = false;
    this.jobAborted = false;

    this.projects = {
      'PALLETIZING_AGV_CELL': {
        name: 'PALLETIZING_AGV_CELL',
        desc: 'Chu trình bốc xếp tự động hoàn chỉnh: Gắp thùng carton dán kín từ cuối Băng tải 3 xếp lên Pallet xe AGV',
        instructions: [
          'NOP',
          "' === CHU TRINH GAP THUNG TU BANG TAI 3 LEN XE AGV ===",
          'MOVJ P000 VJ=50.00',
          'WAIT IN#(1)=ON',
          'WAIT IN#(2)=ON',
          'MOVJ P001 VJ=80.00',
          'MOVL P002 V=250.0 PL=0',
          'DOUT OT#(1) ON',
          'DOUT OT#(2) ON',
          'TIMER T=0.200',
          'MOVL P003 V=300.0',
          'MOVJ P004 VJ=80.00',
          'MOVL P005 V=250.0 PL=0',
          'DOUT OT#(1) OFF',
          'DOUT OT#(2) OFF',
          'TIMER T=0.200',
          'MOVL P004 V=300.0',
          'PULSE OT#(3) T=0.10',
          'MOVJ P000 VJ=80.00',
          'END'
        ]
      },
      'PALLET_LAYER_1': {
        name: 'PALLET_LAYER_1',
        desc: 'Xếp 4 thùng carton lớp 1 vào mặt Pallet AGV (Góc xoay thùng 0 độ)',
        instructions: [
          'NOP',
          "' === XEP 4 THUNG LOP 1 (GOC XOAY 0 DO) ===",
          'MOVJ P000 VJ=50.00',
          'MOVJ P001 VJ=80.00',
          'MOVL P002 V=250.0 PL=0',
          'DOUT OT#(1) ON',
          'DOUT OT#(2) ON',
          'TIMER T=0.200',
          'MOVL P003 V=300.0',
          'MOVJ P004 VJ=80.00',
          'MOVL P005 V=250.0 PL=0',
          'DOUT OT#(1) OFF',
          'DOUT OT#(2) OFF',
          'TIMER T=0.200',
          'MOVL P004 V=300.0',
          'MOVJ P000 VJ=80.00',
          'END'
        ]
      },
      'PALLET_LAYER_2': {
        name: 'PALLET_LAYER_2',
        desc: 'Xếp 4 thùng carton lớp 2 khóa mạch (Xoay so le 90 độ theo trục Yaw T)',
        instructions: [
          'NOP',
          "' === XEP 4 THUNG LOP 2 KHOA MACH (XOAY 90 DO) ===",
          'MOVJ P000 VJ=50.00',
          'MOVJ P001 VJ=80.00',
          'MOVL P002 V=250.0 PL=0',
          'DOUT OT#(1) ON',
          'DOUT OT#(2) ON',
          'TIMER T=0.200',
          'MOVL P003 V=300.0',
          'MOVJ P006 VJ=80.00',
          'MOVL P007 V=250.0 PL=0',
          'DOUT OT#(1) OFF',
          'DOUT OT#(2) OFF',
          'TIMER T=0.200',
          'MOVL P006 V=300.0',
          'MOVJ P000 VJ=80.00',
          'END'
        ]
      },
      'CYCLE_PICK_ONE': {
        name: 'CYCLE_PICK_ONE',
        desc: 'Gắp thử nghiệm 1 thùng duy nhất và quay về vị trí chờ an toàn',
        instructions: [
          'NOP',
          'MOVJ P000 VJ=40.00',
          'MOVJ P001 VJ=60.00',
          'MOVL P002 V=200.0',
          'DOUT OT#(1) ON',
          'DOUT OT#(2) ON',
          'TIMER T=0.300',
          'MOVL P003 V=250.0',
          'MOVJ P000 VJ=60.00',
          'END'
        ]
      }
    };

    // Position Variables Memory Database (P000..P014)
    this.selectedVarIndex = 0;
    this.posVariables = [
      {
        id: 'P000',
        name: 'Vị trí chờ an toàn (Safe Standby)',
        desc: 'Tư thế chờ an toàn giữa cuối Băng tải 3 và trạm đỗ AGV',
        x: -4.500, y: 1.250, z: -1.450, rx: 0.0, ry: 0.0, rz: 0.0,
        s: 90.0, l: 20.12, u: -15.93, r: 0.0, b: -94.19, t: -90.0
      },
      {
        id: 'P001',
        name: 'Tiếp cận nóc thùng (Pick Approach)',
        desc: 'Cách mặt nóc thùng carton 280mm phía trên cữ chặn DI_15',
        x: -3.800, y: 1.160, z: -1.450, rx: 0.0, ry: 0.0, rz: 0.0,
        s: 48.81, l: 1.83, u: -6.96, r: 0.0, b: -84.87, t: -48.81
      },
      {
        id: 'P002',
        name: 'Điểm kẹp & hút thùng (Pick Target)',
        desc: 'Giác hút chạm khít mặt nóc thùng carton dán kín tại DI_15',
        x: -3.800, y: 0.880, z: -1.450, rx: 0.0, ry: 0.0, rz: 0.0,
        s: 48.81, l: -1.42, u: -22.75, r: 0.0, b: -65.83, t: -48.81
      },
      {
        id: 'P003',
        name: 'Nhấc bổng thoát cữ (Lift Clear)',
        desc: 'Nhấc thẳng đứng thùng lên độ cao 1.24m thoát khỏi thành dẫn hướng',
        x: -3.800, y: 1.240, z: -1.450, rx: 0.0, ry: 0.0, rz: 0.0,
        s: 48.81, l: 1.54, u: -1.32, r: 0.0, b: -90.22, t: -48.81
      },
      {
        id: 'P004',
        name: 'Tiếp cận Pallet AGV (Place Approach)',
        desc: 'Xoay mâm J1 đưa thùng sang phía trên tâm Pallet xe AGV',
        x: -5.200, y: 1.150, z: -1.450, rx: 0.0, ry: 0.0, rz: 0.0,
        s: 131.19, l: 1.83, u: -7.62, r: 0.0, b: -84.21, t: -131.19
      },
      {
        id: 'P005',
        name: 'Đặt thùng Tầng 1 (Place Target 0°)',
        desc: 'Hạ thùng đặt chuẩn chỉ lên mặt Pallet xe AGV (Tầng 1: 0 độ)',
        x: -5.200, y: 0.680, z: -1.450, rx: 0.0, ry: 0.0, rz: 0.0,
        s: 131.19, l: -8.10, u: -30.39, r: 0.0, b: -51.51, t: -131.19
      },
      {
        id: 'P006',
        name: 'Tiếp cận Tầng 2 AGV (Place Approach 90°)',
        desc: 'Đưa thùng lên cao trên Pallet và xoay 90 độ chuẩn bị xếp lớp 2',
        x: -5.200, y: 1.350, z: -1.450, rx: 0.0, ry: 0.0, rz: 90.0,
        s: 131.19, l: 0.26, u: 7.39, r: 0.0, b: -97.65, t: -41.19
      },
      {
        id: 'P007',
        name: 'Đặt thùng Tầng 2 (Place Target 90°)',
        desc: 'Hạ đặt thùng lớp 2 khóa mạch xoay 90 độ trên Pallet AGV',
        x: -5.200, y: 0.960, z: -1.450, rx: 0.0, ry: 0.0, rz: 90.0,
        s: 131.19, l: 0.21, u: -18.84, r: 0.0, b: -71.37, t: -41.19
      },
      {
        id: 'P008',
        name: 'Vị trí bảo trì & thay giác hút (Service Pose)',
        desc: 'Nâng cao đầu gắp quay ra lối đi để kỹ thuật viên vệ sinh giác hút',
        x: -4.500, y: 1.550, z: -1.350, rx: 0.0, ry: 0.0, rz: 0.0,
        s: 90.0, l: 19.43, u: 6.00, r: 0.0, b: -115.43, t: -90.0
      },
      { id: 'P009', name: 'Điểm trống người dùng (Custom 9)', desc: 'Chưa cài đặt', x: 0, y: 0, z: 0, rx: 0, ry: 0, rz: 0, s: 0, l: 0, u: 0, r: 0, b: 0, t: 0 },
      { id: 'P010', name: 'Điểm trống người dùng (Custom 10)', desc: 'Chưa cài đặt', x: 0, y: 0, z: 0, rx: 0, ry: 0, rz: 0, s: 0, l: 0, u: 0, r: 0, b: 0, t: 0 },
      { id: 'P011', name: 'Điểm trống người dùng (Custom 11)', desc: 'Chưa cài đặt', x: 0, y: 0, z: 0, rx: 0, ry: 0, rz: 0, s: 0, l: 0, u: 0, r: 0, b: 0, t: 0 },
      { id: 'P012', name: 'Điểm trống người dùng (Custom 12)', desc: 'Chưa cài đặt', x: 0, y: 0, z: 0, rx: 0, ry: 0, rz: 0, s: 0, l: 0, u: 0, r: 0, b: 0, t: 0 },
      { id: 'P013', name: 'Điểm trống người dùng (Custom 13)', desc: 'Chưa cài đặt', x: 0, y: 0, z: 0, rx: 0, ry: 0, rz: 0, s: 0, l: 0, u: 0, r: 0, b: 0, t: 0 },
      { id: 'P014', name: 'Điểm trống người dùng (Custom 14)', desc: 'Chưa cài đặt', x: 0, y: 0, z: 0, rx: 0, ry: 0, rz: 0, s: 0, l: 0, u: 0, r: 0, b: 0, t: 0 }
    ];

    if (this.robot && typeof this.robot.solveIK === 'function') {
      for (const v of this.posVariables) {
        if (/^P00[0-8]$/.test(v.id)) {
          const ik = this.robot.solveIK({ x: v.x, y: v.y, z: v.z }, v.rz || 0);
          if (ik) {
            v.s = Number(ik.j1.toFixed(2));
            v.l = Number(ik.j2.toFixed(2));
            v.u = Number(ik.j3.toFixed(2));
            v.r = Number(ik.j4.toFixed(2));
            v.b = Number((-90.0 - (v.l + v.u)).toFixed(2));
            v.t = Number(ik.j6.toFixed(2));
          }
        }
      }
    }

    // Digital I/O State (Dành riêng cho Trạm Palletizer & AGV)
    this.digitalOutputs = {
      1: { name: 'Giác hút chân không (-82 kPa)', state: false },
      2: { name: 'Má kẹp khí nén (284mm kẹp / 390mm mở)', state: false },
      3: { name: 'Xung báo xong 1 chu trình gắp (100ms)', state: false },
      4: { name: 'Lệnh gọi AGV xuất phát (AGV Dispatch)', state: false },
      5: { name: 'Đèn tháp trạng thái (Tower Lamp OK)', state: true }
    };

    // Buffer Line & Pending Action
    this.bufferLineText = 'MOVJ P001 VJ=50.00';
    this.pendingAction = null;
    this.interlockActive = false;

    // System Message
    this.systemMessage = "Sẵn sàng vận hành. Gạt Mode Switch sang [TEACH] và bóp nhẹ Deadman để bật Servo.";
    this.systemMessageType = "info";

    this.container = null;
    this.floatingHost = null;
    this.domPendant = null;
    this.liveInterval = null;

    this.storageKey = 'dt_palletizer_pendant_v1';
    this._defaultProjectsSnapshot = JSON.parse(JSON.stringify(this.projects));
    this._defaultPosVariablesSnapshot = JSON.parse(JSON.stringify(this.posVariables));
    this.loadFromLocalStorage();
  }

  get robot() {
    return this._robot || this.app.heavyPalletizer || null;
  }

  set robot(r) {
    this._robot = r;
  }

  getCurrentInstructions() {
    const proj = this.projects[this.currentJobName];
    return proj ? proj.instructions : [];
  }

  /**
   * Khởi tạo DOM container và gắn giao diện
   */
  initDOM(containerEl = null) {
    if (containerEl) {
      this.container = containerEl;
      this.dockMode = 'docked';
    }

    let host = document.getElementById('palletizer-pendant-floating');
    if (!host) {
      host = document.createElement('div');
      host.id = 'palletizer-pendant-floating';
      host.className = 'palletizer-pendant-floating';
      host.style.display = 'none';
      document.body.appendChild(host);
    }
    this.floatingHost = host;

    if (!document.getElementById('palletizer-yaskawa-teach-pendant')) {
      this.renderPendantHTML();
      this.bindEvents();
    }

    this.applyDockMode(false);
    this.syncCoordToggleUI();
    this.startLiveUpdateLoop();
  }

  setDockMode(mode, autoShow = false) {
    if (autoShow && typeof autoShow === 'object' && autoShow.nodeType === 1) {
      this.container = autoShow;
      autoShow = true;
    }
    this.dockMode = mode;
    this.applyDockMode(autoShow);
  }

  applyDockMode(autoShow = false) {
    const pendantEl = document.getElementById('palletizer-yaskawa-teach-pendant');
    if (!pendantEl) return;

    if (this.dockMode === 'docked' && this.container) {
      if (this.floatingHost) this.floatingHost.style.display = 'none';
      pendantEl.classList.add('is-docked');
      pendantEl.classList.remove('is-floating');
      pendantEl.style.width = '';
      this.container.appendChild(pendantEl);
      this.updateCoordGizmo();
    } else {
      pendantEl.classList.remove('is-docked');
      pendantEl.classList.add('is-floating');
      pendantEl.style.width = '';
      if (this.floatingHost) {
        this.floatingHost.appendChild(pendantEl);
        if (autoShow) {
          this.floatingHost.style.display = 'block';
          this.updateCoordGizmo();
        }

        if (this.windowPos.x === null || this.windowPos.y === null) {
          this.floatingHost.style.right = '24px';
          this.floatingHost.style.top = '72px';
          this.floatingHost.style.left = 'auto';
        } else {
          this.floatingHost.style.left = `${this.windowPos.x}px`;
          this.floatingHost.style.top = `${this.windowPos.y}px`;
          this.floatingHost.style.right = 'auto';
        }
      }
    }

    const btnDock = document.getElementById('pal-yp-btn-toggle-dock');
    if (btnDock) {
      btnDock.innerHTML = (this.dockMode === 'docked') 
        ? '<span>🪟 Thả nổi</span>' 
        : '<span>📌 Ghim phải</span>';
    }
  }

  toggleFloatWindow() {
    this.setDockMode('floating', true);
    this.show();
  }

  showFloating() {
    if (this.dockMode !== 'floating') {
      if (this.app && this.app.activeWorkstation === 'palletizer') {
        this.app.switchWorkstation('default');
      }
      this.setDockMode('floating', true);
    } else if (this.floatingHost) {
      this.floatingHost.style.display = 'block';
    }
    this.show();
  }

  show() {
    if (this.dockMode === 'floating' && this.floatingHost) {
      const otherArm = document.getElementById('yaskawa-pendant-floating');
      if (otherArm) otherArm.style.display = 'none';
      const otherDelta = document.getElementById('delta-pendant-floating');
      if (otherDelta) otherDelta.style.display = 'none';
      this.floatingHost.style.display = 'block';
      this.updateLiveReadouts();
      this.updateCoordGizmo();
    } else if (this.dockMode === 'docked') {
      this.updateCoordGizmo();
    }
  }

  hide() {
    if (this.floatingHost) {
      this.floatingHost.style.display = 'none';
    }
    if (this.dockMode === 'docked') {
      const mount = document.getElementById('dock-palletizer-pendant-mount');
      if (mount && this.container === mount) {
        mount.style.display = 'none';
      }
      this.setDockMode('floating', false);
    }
    if (this.coordGizmo) {
      this.coordGizmo.setVisible(false);
      this.app?.markSceneDirty?.();
    }
  }

  toggle() {
    if (this.dockMode === 'floating' && this.floatingHost) {
      if (this.floatingHost.style.display === 'none' || !this.floatingHost.style.display) {
        this.show();
      } else {
        this.hide();
      }
    } else if (this.dockMode === 'docked') {
      const mount = document.getElementById('dock-palletizer-pendant-mount');
      if (mount && mount.style.display !== 'none') {
        this.hide();
      } else {
        this.show();
      }
    }
  }

  /**
   * Render Master HTML cấu trúc chuẩn Yaskawa YRC1000 Teach Pendant
   */
  renderPendantHTML() {
    const html = `
      <div id="palletizer-yaskawa-teach-pendant" class="yaskawa-teach-pendant palletizer-yaskawa-pendant ${this.dockMode === 'docked' ? 'is-docked' : 'is-floating'}">
        
        <!-- TOP HEADER: CARRY HANDLE & CONTROLS -->
        <div class="yp-chassis-top-handle" id="pal-yp-drag-handle">
          <div class="yp-handle-grip">
            <span class="yp-brand-emboss" style="color: #f59e0b;">PALLETIZER 6-DOF</span>
            <span class="yp-model-badge">KUKA KR210 // TEACH PENDANT</span>
            <span class="yp-active-proj-pill" id="pal-yp-header-active-proj">JOB: ${this.currentJobName}</span>
          </div>

          <div class="yp-window-controls">
            <button class="yp-win-btn" id="pal-yp-btn-toggle-dock" title="Ghim sang phải / Thả nổi tự do">
              ${this.dockMode === 'docked' ? '🪟 Thả nổi' : '📌 Ghim'}
            </button>
            <button class="yp-win-btn" id="pal-yp-btn-minimize" title="Thu nhỏ / Mở rộng">
              ➖
            </button>
            <button class="yp-win-btn yp-win-close" id="pal-yp-btn-close" title="Ẩn tay cầm">
              ✕
            </button>
          </div>
        </div>

        <div class="yp-pendant-body" id="pal-yp-pendant-body">
          
          <!-- UPPER PHYSICAL CONTROLS DECK -->
          <div class="yp-upper-deck">
            
            <!-- Rotary Mode Switch: [TEACH] - [PLAY] - [REMOTE] -->
            <div class="yp-mode-switch-group">
              <span class="yp-deck-label">MODE SWITCH</span>
              <div class="yp-rotary-dial-wrap" id="pal-yp-mode-rotary" title="Click để xoay chìa khóa: TEACH - PLAY - REMOTE">
                <div class="yp-rotary-labels">
                  <span class="yp-mode-lbl mode-teach" data-mode="0">TEACH</span>
                  <span class="yp-mode-lbl mode-play" data-mode="1">PLAY</span>
                  <span class="yp-mode-lbl mode-remote" data-mode="2">REMOTE</span>
                </div>
                <div class="yp-rotary-knob pos-teach" id="pal-yp-knob-indicator">
                  <div class="yp-knob-notch"></div>
                  <div class="yp-knob-keyhole"></div>
                </div>
              </div>
            </div>

            <!-- Center Industrial Buttons: [START], [HOLD], [SERVO ON READY] -->
            <div class="yp-transport-buttons-group">
              <div class="yp-btn-col">
                <button class="yp-dome-btn btn-start" id="pal-yp-btn-start" title="[START] Bắt đầu chạy tự động Job đang chọn trong chế độ PLAY">
                  <span class="yp-btn-glow"></span>
                  <span class="yp-btn-text">START</span>
                </button>
                <span class="yp-btn-sublabel">CHẠY TỰ ĐỘNG</span>
              </div>

              <div class="yp-btn-col">
                <button class="yp-dome-btn btn-hold" id="pal-yp-btn-hold" title="[HOLD] Tạm dừng chuyển động robot">
                  <span class="yp-btn-glow"></span>
                  <span class="yp-btn-text">HOLD</span>
                </button>
                <span class="yp-btn-sublabel">TẠM DỪNG</span>
              </div>

              <div class="yp-btn-col">
                <button class="yp-servo-btn" id="pal-yp-btn-servo-ready" title="[SERVO ON READY] Sẵn sàng cấp nguồn động lực / Bật Servo">
                  <div class="yp-servo-led-ring">
                    <span class="yp-servo-led active" id="pal-yp-led-servo"></span>
                  </div>
                  <span class="yp-servo-btn-text">SERVO ON<br>READY</span>
                </button>
                <span class="yp-btn-sublabel" id="pal-yp-lbl-servo-status">SERVO: ON</span>
              </div>
            </div>

            <!-- Emergency Stop Mushroom Button -->
            <div class="yp-estop-group">
              <span class="yp-deck-label">DỪNG KHẨN CẤP</span>
              <button class="yp-estop-mushroom" id="pal-yp-btn-estop" title="Nhấn [EMERGENCY STOP] để ngắt ngay lập tức nguồn servo. Xoay phải để reset.">
                <div class="yp-estop-head">
                  <span class="yp-estop-text">EMERGENCY<br>STOP</span>
                  <span class="yp-estop-arrow">◄ RESET ►</span>
                </div>
              </button>
            </div>

          </div>

          <!-- Deadman Switch (Enable Switch) Bar -->
          <div class="yp-deadman-bar">
            <div class="yp-deadman-info">
              <span class="yp-deadman-title">DEADMAN SWITCH (ENABLE SWITCH - MẶT SAU):</span>
              <span class="yp-deadman-state-badge badge-safe" id="pal-yp-deadman-state-badge">LIGHT SQUEEZE (ON - SAFE)</span>
            </div>

            <div class="yp-deadman-selector">
              <button class="yp-dm-btn" data-dm="0" id="pal-yp-dm-0" title="Nhả tay (OFF - Ngắt nguồn)">0: RELEASE (OFF)</button>
              <button class="yp-dm-btn active" data-dm="1" id="pal-yp-dm-1" title="Bóp nhẹ nấc giữa (ON - SAFE)">1: LIGHT SQUEEZE (ON)</button>
              <button class="yp-dm-btn" data-dm="2" id="pal-yp-dm-2" title="Bóp quá chặt (OFF - PANIC)">2: TIGHT SQUEEZE (OFF)</button>
            </div>
          </div>

          <!-- 5-ZONE YASKAWA LCD TOUCH SCREEN -->
          <div class="yp-lcd-screen-frame">
            
            <!-- ZONE 1: MENU AREA (TOP) -->
            <div class="yp-screen-zone-1 yp-menu-bar">
              <div class="yp-menu-item">
                <span>DATA ▼</span>
                <div class="yp-dropdown-menu">
                  <div class="yp-dd-item" id="pal-yp-mi-save-job">💾 Lưu Project hiện tại</div>
                  <div class="yp-dd-item" id="pal-yp-mi-reload-presets">🔄 Nạp lại mẫu mặc định</div>
                  <div class="yp-dd-item" id="pal-yp-mi-export-vars">📋 Xuất tọa độ P-Variables</div>
                </div>
              </div>
              <div class="yp-menu-item">
                <span>EDIT ▼</span>
                <div class="yp-dropdown-menu">
                  <div class="yp-dd-item" id="pal-yp-mi-ins-nop">➕ Chèn NOP</div>
                  <div class="yp-dd-item" id="pal-yp-mi-ins-movj">➕ Chèn MOVJ VJ=50.00</div>
                  <div class="yp-dd-item" id="pal-yp-mi-ins-movl">➕ Chèn MOVL V=250.0</div>
                  <div class="yp-dd-item" id="pal-yp-mi-ins-dout">⚡ Chèn DOUT OT#(1) ON</div>
                  <div class="yp-dd-item" id="pal-yp-mi-del-line">❌ Xóa dòng hiện tại</div>
                </div>
              </div>
              <div class="yp-menu-item">
                <span>DISPLAY ▼</span>
                <div class="yp-dropdown-menu">
                  <div class="yp-dd-item" id="pal-yp-mi-toggle-trail">📈 Đồ Thị Quỹ Đạo 3D (Bật/Ẩn)</div>
                  <div class="yp-dd-item" id="pal-yp-mi-clear-trail">🧹 Xóa Đồ Thị Quỹ Đạo 3D</div>
                  <div class="yp-dd-item" id="pal-yp-mi-show-dh">📐 Bật/Tắt Khung tọa độ DH {0}..{6}</div>
                  <div class="yp-dd-item" id="pal-yp-mi-show-drop">📍 Bật/Tắt Đường dọi tâm gắp</div>
                </div>
              </div>
              <div class="yp-menu-item">
                <span>UTILITY ▼</span>
                <div class="yp-dropdown-menu">
                  <div class="yp-dd-item" id="pal-yp-mi-help">❓ Hướng dẫn lập trình Palletizer</div>
                  <div class="yp-dd-item" id="pal-yp-mi-reset-standby">🏠 Về vị trí chờ Standby an toàn</div>
                </div>
              </div>
              <button type="button" class="yp-lcd-expand-btn" id="pal-yp-btn-lcd-expand" title="Mở rộng / Thu gọn khung màn hình LCD">⤢ MỞ RỘNG</button>
            </div>

            <!-- ZONE 2: STATUS AREA -->
            <div class="yp-screen-zone-2 yp-status-bar">
              <span class="yp-status-icon icon-mode" id="pal-yp-ico-mode" title="Chế độ vận hành">
                <span class="ico-symbol">⚙</span>
                <span class="ico-text" id="pal-yp-txt-mode">TEACH</span>
              </span>

              <span class="yp-status-icon icon-coord" id="pal-yp-ico-coord" title="Hệ tọa độ Jog">
                <span class="ico-symbol">☩</span>
                <span class="ico-text" id="pal-yp-txt-coord">JOINT</span>
              </span>

              <span class="yp-status-icon icon-speed" id="pal-yp-ico-speed" title="Cấp tốc độ manual">
                <span class="ico-symbol" id="pal-yp-sym-speed">⚡⚡</span>
                <span class="ico-text" id="pal-yp-txt-speed">MED</span>
              </span>

              <span class="yp-status-icon icon-state" id="pal-yp-ico-state" title="Trạng thái thực thi">
                <span class="ico-symbol" id="pal-yp-sym-state">⏹</span>
                <span class="ico-text" id="pal-yp-txt-state">STOP</span>
              </span>

              <span class="yp-status-icon icon-tool" title="Dụng cụ gắp đang chọn">
                <span class="ico-symbol">🛠</span>
                <span class="ico-text">TOOL:00</span>
              </span>

              <span class="yp-status-icon icon-servo active" id="pal-yp-ico-servo" title="Trạng thái Servo On">
                <span class="ico-led on" id="pal-yp-stat-servo-led"></span>
                <span class="ico-text">SERVO ON</span>
              </span>
            </div>

            <!-- MIDDLE ROW: ZONE 3 (MAIN MENU) + ZONE 4 (DISPLAY AREA) -->
            <div class="yp-screen-middle-row">
              
              <!-- ZONE 3: MAIN MENU (LEFT VERTICAL TABS) -->
              <div class="yp-screen-zone-3 yp-main-menu-col">
                <button class="yp-menu-btn active" data-screen="JOB" id="pal-yp-tab-job" title="Quản lý và soạn thảo tập lệnh INFORM III">
                  <span class="yp-mbtn-ico">📁</span>
                  <span class="yp-mbtn-txt">JOB / PROJ</span>
                </button>

                <button class="yp-menu-btn" data-screen="VARIABLE" id="pal-yp-tab-var" title="Quản lý biến tọa độ P000..P014 và dạy điểm Teach Current Pose">
                  <span class="yp-mbtn-ico">🔢</span>
                  <span class="yp-mbtn-txt">VARIABLE</span>
                </button>

                <button class="yp-menu-btn" data-screen="INOUT" id="pal-yp-tab-io" title="Bảng điều khiển & Giám sát tín hiệu I/O Trạm Palletizer & AGV">
                  <span class="yp-mbtn-ico">🔄</span>
                  <span class="yp-mbtn-txt">IN/OUT</span>
                </button>

                <button class="yp-menu-btn" data-screen="ROBOT" id="pal-yp-tab-robot" title="Giám sát góc khớp 6 trục, tọa độ Đề-các TCP và xung Encoder">
                  <span class="yp-mbtn-ico">🤖</span>
                  <span class="yp-mbtn-txt">ROBOT</span>
                </button>

                <button class="yp-menu-btn" data-screen="SYSTEM" id="pal-yp-tab-sys" title="Thông tin cấu hình bộ điều khiển YRC1000 & KUKA KR210 / GP180">
                  <span class="yp-mbtn-ico">ℹ️</span>
                  <span class="yp-mbtn-txt">SYS INFO</span>
                </button>
              </div>

              <!-- ZONE 4: GENERAL PURPOSE DISPLAY AREA -->
              <div class="yp-screen-zone-4 yp-general-display" id="pal-yp-zone4-container">
                <!-- Nội dung được cập nhật động qua updateScreenZone4() -->
              </div>

            </div>

            <!-- ZONE 5: HUMAN INTERFACE (BUFFER LINE & PROMPT LINE) -->
            <div class="yp-screen-zone-5 yp-human-interface">
              <div class="yp-buffer-line-box">
                <span class="yp-buffer-label">BUFFER:</span>
                <input type="text" class="yp-buffer-input" id="pal-yp-buffer-input" value="${this.bufferLineText}" spellcheck="false">
                <button class="yp-buffer-btn" id="pal-yp-btn-apply-buffer" title="Áp dụng câu lệnh vào dòng hiện tại của Job">APPLY BUFFER</button>
              </div>

              <div class="yp-prompt-line type-info" id="pal-yp-prompt-line">
                <span class="yp-prompt-prefix" id="pal-yp-prompt-prefix">[INFO]</span>
                <span class="yp-prompt-text" id="pal-yp-prompt-text">${this.systemMessage}</span>
              </div>
            </div>

          </div>

          <!-- LOWER PHYSICAL BUTTON DECK (JOGGING, EDITING & TESTING) -->
          <div class="yp-lower-deck">
            
            <!-- Left Deck: 6-Axis Jog Keys (12 Buttons) with Multi-Coordinate Frame Selector -->
            <div class="yp-jog-panel">
              <div class="yp-jog-header">
                <span class="yp-sub-title">CỤM PHÍM JOG 6 TRỤC (NHẤN & GIỮ ĐỂ DI CHUYỂN)</span>
                <div class="yp-coord-cycle-wrap">
                  <button type="button" class="yp-hardware-key btn-coord-collapse" id="pal-yp-btn-toggle-coord-panel" title="Ẩn/Hiện thanh chọn các hệ tọa độ tùy chỉnh (WORLD, BASE, TOOL, CYL, USER)">
                    👁️ Ẩn Tọa Độ
                  </button>
                  <button class="yp-hardware-key btn-coord" id="pal-yp-key-coord" title="Luân chuyển hệ tọa độ: JOINT -> WORLD -> BASE -> TOOL -> CYL -> USER">
                    [COORD]
                  </button>
                  <span class="yp-coord-badge" id="pal-yp-jog-coord-badge">${this.currentCoord}</span>
                </div>
              </div>

              <!-- Collapsible Custom Coordinate System Panel -->
              <div class="coord-custom-panel" id="pal-yp-coord-custom-panel" style="display: ${this.showCoordSelector ? 'flex' : 'none'};">
                <!-- Direct Coordinate System Selector Pills + 3D Gizmo Toggle -->
                <div class="coord-pill-bar" id="pal-yp-coord-pill-bar">
                  ${SERIAL_COORD_MODES.map(m => `
                    <button type="button" class="coord-pill-btn ${this.currentCoord === m ? 'active' : ''}" data-coord="${m}" title="${COORD_META[m].desc}">
                      ${COORD_META[m].icon} ${m}
                    </button>
                  `).join('')}
                  <button type="button" class="coord-gizmo-toggle ${this.showCoordGizmo ? 'active' : ''}" id="pal-yp-btn-toggle-gizmo" title="Bật/Tắt hiển thị hệ trục tọa độ 3D tại đầu gắp TCP">
                    ${this.showCoordGizmo ? '🧭 Trục 3D: BẬT' : '🚫 Trục 3D: ẨN'}
                  </button>
                </div>

                <div class="coord-info-bar" id="pal-yp-coord-info-bar">
                  ${COORD_META[this.currentCoord].desc}
                </div>

                <!-- Auto-level wrist J5 toggle in JOINT mode -->
                <label class="pal-autolevel-row" id="pal-yp-autolevel-row" style="display: ${this.currentCoord === 'JOINT' ? 'flex' : 'none'};">
                  <input type="checkbox" id="pal-yp-chk-autolevel" ${this.autoLevelJ5InJoint ? 'checked' : ''}>
                  <span>Giữ mặt bàn kẹp song song sàn khi Jog L / U (Auto J5)</span>
                </label>

                <!-- User Frame UF#1 Custom Orientation Bar (Visible when USER selected) -->
                <div class="user-frame-bar" id="pal-yp-user-frame-bar" style="display: ${this.currentCoord === 'USER' ? 'flex' : 'none'};">
                  <span class="uf-title">UF#1:</span>
                  <label>Yaw° <input type="number" class="uf-input" id="pal-yp-uf-yaw" value="${this.userFrame.yaw}" step="5"></label>
                  <label>Pitch° <input type="number" class="uf-input" id="pal-yp-uf-pitch" value="${this.userFrame.pitch}" step="5"></label>
                  <label>Roll° <input type="number" class="uf-input" id="pal-yp-uf-roll" value="${this.userFrame.roll}" step="5"></label>
                  <div class="uf-presets">
                    ${Object.entries(USER_FRAME_PRESETS).map(([k, p]) => `
                      <button type="button" class="uf-preset-btn ${this.userFrame.preset === k ? 'active' : ''}" data-preset="${k}" title="${p.label}">${k === 'ZERO' ? '0°' : k === 'ROT30' ? '30°' : k === 'ROT45' ? '45°' : 'N15°'}</button>
                    `).join('')}
                  </div>
                </div>
              </div>

              <!-- Industrial Collision Guard Strip (FSU / SHOCK LOCK) -->
              <div class="collision-guard-strip" id="pal-yp-col-strip">
                <span class="col-status-badge col-badge-ok" id="pal-yp-col-badge">🛡️ FSU GUARD: OK</span>
                <div class="col-strip-actions">
                  <button type="button" class="col-mode-btn" id="pal-yp-btn-col-mode" title="Đổi chế độ bảo vệ: FSU_GUARD ↔ SHOCK_LOCK">🛡️ FSU</button>
                  <button type="button" class="col-reset-btn" id="pal-yp-btn-col-reset" title="Reset khóa va chạm Robot Palletizer">🔄 RESET</button>
                  <button type="button" class="col-zones-btn" id="pal-yp-btn-col-zones" title="Bật/Tắt khung vùng an toàn 3D">👁️ Vùng 3D</button>
                </div>
              </div>

              <!-- 12 Physical Axis Keys Grid (S, L, U, R, B, T / X, Y, Z, Rx, Ry, Rz) -->
              <div class="yp-axis-keys-grid" id="pal-yp-axis-grid">
                
                <!-- Axis 1: J1 / S-Axis (Xoay bệ đế) -->
                <div class="yp-jog-pair" data-axis-index="0">
                  <button class="yp-jog-key btn-neg pal-yp-jkey" data-axis="0" data-dir="-1" id="pal-yp-key-s-neg">
                    <span class="yp-jkey-sym">S -</span>
                  </button>
                  <button class="yp-jog-key btn-pos pal-yp-jkey" data-axis="0" data-dir="1" id="pal-yp-key-s-pos">
                    <span class="yp-jkey-sym">S +</span>
                  </button>
                </div>

                <!-- Axis 2: J2 / L-Axis (Cánh tay dưới) -->
                <div class="yp-jog-pair" data-axis-index="1">
                  <button class="yp-jog-key btn-neg pal-yp-jkey" data-axis="1" data-dir="-1" id="pal-yp-key-l-neg">
                    <span class="yp-jkey-sym">L -</span>
                  </button>
                  <button class="yp-jog-key btn-pos pal-yp-jkey" data-axis="1" data-dir="1" id="pal-yp-key-l-pos">
                    <span class="yp-jkey-sym">L +</span>
                  </button>
                </div>

                <!-- Axis 3: J3 / U-Axis (Cánh tay trên) -->
                <div class="yp-jog-pair" data-axis-index="2">
                  <button class="yp-jog-key btn-neg pal-yp-jkey" data-axis="2" data-dir="-1" id="pal-yp-key-u-neg">
                    <span class="yp-jkey-sym">U -</span>
                  </button>
                  <button class="yp-jog-key btn-pos pal-yp-jkey" data-axis="2" data-dir="1" id="pal-yp-key-u-pos">
                    <span class="yp-jkey-sym">U +</span>
                  </button>
                </div>

                <!-- Axis 4: J4 / R-Axis (Xoay cổ tay R) -->
                <div class="yp-jog-pair" data-axis-index="3">
                  <button class="yp-jog-key btn-neg pal-yp-jkey" data-axis="3" data-dir="-1" id="pal-yp-key-r-neg">
                    <span class="yp-jkey-sym">R -</span>
                  </button>
                  <button class="yp-jog-key btn-pos pal-yp-jkey" data-axis="3" data-dir="1" id="pal-yp-key-r-pos">
                    <span class="yp-jkey-sym">R +</span>
                  </button>
                </div>

                <!-- Axis 5: J5 / B-Axis (Gật cổ tay B) -->
                <div class="yp-jog-pair" data-axis-index="4">
                  <button class="yp-jog-key btn-neg pal-yp-jkey" data-axis="4" data-dir="-1" id="pal-yp-key-b-neg">
                    <span class="yp-jkey-sym">B -</span>
                  </button>
                  <button class="yp-jog-key btn-pos pal-yp-jkey" data-axis="4" data-dir="1" id="pal-yp-key-b-pos">
                    <span class="yp-jkey-sym">B +</span>
                  </button>
                </div>

                <!-- Axis 6: J6 / T-Axis (Xoay mặt bích T) -->
                <div class="yp-jog-pair" data-axis-index="5">
                  <button class="yp-jog-key btn-neg pal-yp-jkey" data-axis="5" data-dir="-1" id="pal-yp-key-t-neg">
                    <span class="yp-jkey-sym">T -</span>
                  </button>
                  <button class="yp-jog-key btn-pos pal-yp-jkey" data-axis="5" data-dir="1" id="pal-yp-key-t-pos">
                    <span class="yp-jkey-sym">T +</span>
                  </button>
                </div>

              </div>

              <!-- Manual Speed Regulation Row (FAST, SLOW, HIGH SPEED) -->
              <div class="yp-speed-row">
                <button class="yp-hardware-key btn-spd" id="pal-yp-key-spd-fast" title="Tăng cấp tốc độ: INCH -> LOW -> MED -> HIGH">
                  ▲ FAST
                </button>
                <button class="yp-hardware-key btn-spd" id="pal-yp-key-spd-slow" title="Giảm cấp tốc độ: HIGH -> MED -> LOW -> INCH">
                  ▼ SLOW
                </button>
                <button class="yp-hardware-key btn-high-speed" id="pal-yp-key-spd-high" title="Giữ phím này để tăng vọt tốc độ Jog x2.5">
                  ⚡ HIGH SPEED
                </button>
                <span class="yp-cur-speed-pill" id="pal-yp-cur-speed-pill">${this.jogSpeeds[this.jogSpeedMode].label}</span>
              </div>
            </div>

            <!-- Right Deck: Command, Editing, Teach & Auto Testing Controls -->
            <div class="yp-command-panel">
              <span class="yp-sub-title">PHÍM LẬP TRÌNH & THAO TÁC LỆNH</span>

              <div class="yp-cmd-grid">
                <button class="yp-hardware-key btn-inform-list" id="pal-yp-key-inform-list" title="Mở danh mục tra cứu thư viện lệnh INFORM III">
                  INFORM LIST
                </button>
                <button class="yp-hardware-key" id="pal-yp-key-modify" title="[MODIFY] Bắt đầu sửa câu lệnh hoặc sửa tọa độ điểm">
                  MODIFY
                </button>
                <button class="yp-hardware-key" id="pal-yp-key-insert" title="[INSERT] Chèn câu lệnh từ Buffer vào Job">
                  INSERT
                </button>
                <button class="yp-hardware-key btn-delete" id="pal-yp-key-delete" title="[DELETE] Xóa câu lệnh đang chọn">
                  DELETE
                </button>

                <button class="yp-hardware-key btn-enter" id="pal-yp-key-enter" title="[ENTER] Xác nhận câu lệnh hoặc hoàn tất Teach tọa độ">
                  ENTER ↵
                </button>
                <button class="yp-hardware-key" id="pal-yp-key-select" title="[SELECT] Chọn đối tượng">
                  SELECT
                </button>
                <button class="yp-hardware-key btn-cancel" id="pal-yp-key-cancel" title="[CANCEL] Hủy bỏ thao tác">
                  CANCEL
                </button>

                <button class="yp-hardware-key" id="pal-yp-key-area" title="[AREA]">
                  AREA
                </button>
                <button class="yp-hardware-key btn-interlock" id="pal-yp-key-interlock" title="[INTERLOCK] Khóa liên động">
                  INTERLOCK
                </button>
                <button class="yp-hardware-key btn-test-start" id="pal-yp-key-test-start" title="[TEST START] Nhấn để chạy thử Job trong chế độ TEACH">
                  TEST START
                </button>

                <button class="yp-hardware-key btn-fwd" id="pal-yp-key-fwd" title="[FWD] Thực thi tiến 1 bước câu lệnh">
                  FWD ►
                </button>
                <button class="yp-hardware-key btn-bwd" id="pal-yp-key-bwd" title="[BWD] Lùi lại 1 câu lệnh">
                  ◄ BWD
                </button>
              </div>

              <!-- D-Pad Directional Nav + Numeric Keypad Row -->
              <div class="yp-dpad-numeric-row">
                <div class="yp-dpad">
                  <button class="yp-dpad-btn up" id="pal-yp-dpad-up">▲</button>
                  <button class="yp-dpad-btn left" id="pal-yp-dpad-left">◀</button>
                  <button class="yp-dpad-btn down" id="pal-yp-dpad-down">▼</button>
                  <button class="yp-dpad-btn right" id="pal-yp-dpad-right">▶</button>
                </div>

                <div class="yp-numeric-quick">
                  <button class="yp-num-key" data-num="0">0</button>
                  <button class="yp-num-key" data-num="1">1</button>
                  <button class="yp-num-key" data-num="2">2</button>
                  <button class="yp-num-key" data-num="3">3</button>
                  <button class="yp-num-key" data-num="4">4</button>
                  <button class="yp-num-key" data-num="5">5</button>
                  <button class="yp-num-key" data-num=".">.</button>
                  <button class="yp-num-key" data-num="-">-</button>
                </div>
              </div>

            </div>

          </div>

        </div>

        <!-- INFORM LIST PALETTE MODAL (Ẩn mặc định) -->
        <div class="yp-inform-modal" id="pal-yp-inform-modal" style="display: none;">
          <div class="yp-inform-modal-content">
            <div class="yp-inform-modal-header">
              <span>DANH MỤC LỆNH INFORM III (PALLETIZING)</span>
              <button class="yp-modal-close" id="pal-yp-btn-close-modal">✕</button>
            </div>
            <div class="yp-inform-tabs">
              <button class="yp-itab-btn active" data-it="MOTION">MOTION</button>
              <button class="yp-itab-btn" data-it="IO">I / O</button>
              <button class="yp-itab-btn" data-it="FLOW">FLOW</button>
            </div>
            <div class="yp-inform-list-body" id="pal-yp-modal-cmd-list">
              <!-- Render danh sách lệnh qua renderInformModalCmds() -->
            </div>
          </div>
        </div>

      </div>
    `;

    this.floatingHost.innerHTML = html;
    this.domPendant = document.getElementById('palletizer-yaskawa-teach-pendant');
    this.updateScreenZone4();
    this.updateJogKeyLabels();
  }

  setCoordinateMode(mode) {
    if (!SERIAL_COORD_MODES.includes(mode)) return;
    this.currentCoord = mode;
    if (mode === 'JOINT') {
      this.app?.singularityEngine?.resetOverload('palletizer');
      if (this.servoReady) this.servoOn = true;
    }
    this.updateJogKeyLabels();
    this.updatePendantDisplay();
    this.updateCoordGizmo();
    this.app?.syncSingularityUI?.('palletizer');
    this.app?.markSceneDirty?.();
    const meta = COORD_META[mode];
    this.setHumanMessage(`Chuyển hệ tọa độ Jog sang [${mode}]: ${meta ? meta.desc : ''}`, 'info');
  }

  isPendantVisible() {
    if (this.dockMode === 'docked' && this.container) {
      if (this.container.id === 'dock-palletizer-pendant-mount') {
        return this.container.style.display !== 'none';
      }
      if (this.container.id === 'workstation-container') {
        return !this.container.hidden && this.container.style.display !== 'none';
      }
      return true;
    }
    return Boolean(this.floatingHost && this.floatingHost.style.display !== 'none');
  }

  updateCoordGizmo(activeAxis = null) {
    if (!this.coordGizmo || !this.robot) return;
    const shouldShow = this.showCoordGizmo && this.isPendantVisible();
    this.coordGizmo.setVisible(shouldShow);
    if (!shouldShow) return;

    if (this.currentCoord === 'JOINT' && activeAxis !== null && activeAxis >= 0 && activeAxis < 6) {
      const desc = getSerial6DOFDescriptor(this.robot);
      if (desc && desc.groups[activeAxis]) {
        this.robot.root.updateMatrixWorld(true);
        const wp = new THREE.Vector3();
        const rMat = new THREE.Matrix3();
        const wAx = new THREE.Vector3();
        desc.groups[activeAxis].getWorldPosition(wp);
        rMat.setFromMatrix4(desc.groups[activeAxis].matrixWorld);
        wAx.copy(desc.localAxes[activeAxis]).applyMatrix3(rMat).normalize();
        const jNames = ['J1 (S)', 'J2 (L)', 'J3 (U)', 'J4 (R)', 'J5 (B)', 'J6 (T)'];
        this.coordGizmo.updateJointHighlight(wp, wAx, jNames[activeAxis]);
      }
    }

    const basis = getSerialFrameBasis(this.robot, this.currentCoord, this.userFrame);
    if (basis) {
      this.coordGizmo.updateFromBasis(basis, this.currentCoord);
    }
  }

  syncCoordToggleUI() {
    const pendantRoot = document.getElementById('palletizer-yaskawa-teach-pendant');
    if (!pendantRoot) return;
    const panel = pendantRoot.querySelector('#pal-yp-coord-custom-panel');
    if (panel) panel.style.display = this.showCoordSelector ? 'flex' : 'none';
    const btnPanel = pendantRoot.querySelector('#pal-yp-btn-toggle-coord-panel');
    if (btnPanel) {
      btnPanel.classList.toggle('active', !this.showCoordSelector);
      btnPanel.textContent = this.showCoordSelector ? '👁️ Ẩn Tọa Độ' : '🧭 Chọn Tọa Độ';
    }
    const btnGizmo = pendantRoot.querySelector('#pal-yp-btn-toggle-gizmo');
    if (btnGizmo) {
      btnGizmo.classList.toggle('active', this.showCoordGizmo);
      btnGizmo.textContent = this.showCoordGizmo ? '🧭 Trục 3D: BẬT' : '🚫 Trục 3D: ẨN';
    }
  }

  /**
   * Cập nhật nhãn phím Jog linh hoạt theo 6 Hệ tọa độ: JOINT, WORLD, BASE, TOOL, CYL, USER
   */
  updateJogKeyLabels() {
    const meta = COORD_META[this.currentCoord] || COORD_META.JOINT;
    const labels = meta.serialKeys;
    const tags = meta.serialTags;
    const keys = ['s', 'l', 'u', 'r', 'b', 't'];
    const pendantRoot = document.getElementById('palletizer-yaskawa-teach-pendant');

    for (let i = 0; i < 6; i++) {
      const bNeg = document.getElementById(`pal-yp-key-${keys[i]}-neg`);
      const bPos = document.getElementById(`pal-yp-key-${keys[i]}-pos`);
      if (bNeg) bNeg.querySelector('.yp-jkey-sym').textContent = labels[i][0];
      if (bPos) bPos.querySelector('.yp-jkey-sym').textContent = labels[i][1];

      const pair = bNeg ? bNeg.closest('.yp-jog-pair') : null;
      if (pair) {
        pair.classList.remove('axis-x', 'axis-y', 'axis-z', 'axis-j');
        pair.classList.add(`axis-${tags[i] || 'j'}`);
      }
    }

    const badge = document.getElementById('pal-yp-jog-coord-badge');
    if (badge) {
      badge.textContent = this.currentCoord;
      badge.style.color = meta.color;
      badge.style.borderColor = meta.color;
    }

    if (pendantRoot) {
      pendantRoot.querySelectorAll('#pal-yp-coord-pill-bar .coord-pill-btn').forEach(btn => {
        btn.classList.toggle('active', btn.dataset.coord === this.currentCoord);
      });
      const infoBar = pendantRoot.querySelector('#pal-yp-coord-info-bar');
      if (infoBar) infoBar.textContent = meta.desc;
      const autoRow = pendantRoot.querySelector('#pal-yp-autolevel-row');
      if (autoRow) autoRow.style.display = (this.currentCoord === 'JOINT') ? 'flex' : 'none';
      const ufBar = pendantRoot.querySelector('#pal-yp-user-frame-bar');
      if (ufBar) ufBar.style.display = (this.currentCoord === 'USER') ? 'flex' : 'none';
    }
  }

  /**
   * Gắn toàn bộ sự kiện điều khiển bàn phím, nút bấm công nghiệp và JOG
   */
  bindEvents() {
    // 1. Kéo thả cửa sổ nổi tự do (Drag & Drop)
    const handle = document.getElementById('pal-yp-drag-handle');
    if (handle) {
      handle.addEventListener('mousedown', (e) => {
        if (this.dockMode === 'docked' || e.target.closest('.yp-window-controls')) return;
        this.isDragging = true;
        const rect = this.floatingHost.getBoundingClientRect();
        this.dragOffset.x = e.clientX - rect.left;
        this.dragOffset.y = e.clientY - rect.top;
      });

      window.addEventListener('mousemove', (e) => {
        if (!this.isDragging || this.dockMode === 'docked') return;
        const left = Math.max(10, Math.min(window.innerWidth - 495, e.clientX - this.dragOffset.x));
        const top = Math.max(10, Math.min(window.innerHeight - 200, e.clientY - this.dragOffset.y));
        this.floatingHost.style.left = `${left}px`;
        this.floatingHost.style.top = `${top}px`;
        this.floatingHost.style.right = 'auto';
        this.windowPos = { x: left, y: top };
      });

      window.addEventListener('mouseup', () => {
        this.isDragging = false;
      });
    }

    // 2. Nút điều khiển cửa sổ: Dock, Minimize, Close
    const palRoot = document.getElementById('palletizer-yaskawa-teach-pendant');
    const btnDock = document.getElementById('pal-yp-btn-toggle-dock');
    if (btnDock) {
      btnDock.addEventListener('click', () => {
        if (this.dockMode === 'docked') {
          const mount = document.getElementById('dock-palletizer-pendant-mount');
          if (mount && this.container === mount) {
            mount.style.display = 'none';
          }
          if (this.app && this.app.activeWorkstation === 'palletizer') {
            this.app.switchWorkstation('default');
          }
          this.setDockMode('floating', true);
          this.show();
        } else {
          if (this.app) {
            this.app.switchWorkstation('palletizer');
          } else {
            this.setDockMode('docked');
          }
        }
      });
    }

    const btnMin = document.getElementById('pal-yp-btn-minimize');
    const bodyEl = document.getElementById('pal-yp-pendant-body');
    if (btnMin && bodyEl) {
      btnMin.addEventListener('click', () => {
        this.isMinimized = !this.isMinimized;
        bodyEl.style.display = this.isMinimized ? 'none' : 'flex';
        btnMin.textContent = this.isMinimized ? '➕' : '➖';
      });
    }

    const btnClose = document.getElementById('pal-yp-btn-close');
    if (btnClose) {
      btnClose.addEventListener('click', () => this.hide());
    }

    // 3. Cụm công tắc xoay Mode Switch [TEACH - PLAY - REMOTE]
    const dialWrap = document.getElementById('pal-yp-mode-rotary');
    if (dialWrap) {
      dialWrap.addEventListener('click', () => {
        const nextMode = (this.robotMode + 1) % 3;
        this.setRobotMode(nextMode);
      });
    }

    document.querySelectorAll('#pal-yp-mode-rotary .yp-mode-lbl').forEach(lbl => {
      lbl.addEventListener('click', (e) => {
        e.stopPropagation();
        const m = parseInt(lbl.dataset.mode, 10);
        this.setRobotMode(m);
      });
    });

    // 4. Công tắc an toàn Deadman Switch (3 nấc)
    (palRoot || document).querySelectorAll('.yp-deadman-selector .yp-dm-btn').forEach(btn => {
      btn.addEventListener('click', () => {
        const dm = parseInt(btn.dataset.dm, 10);
        this.setDeadmanState(dm);
      });
    });

    // 5. Nút E-STOP Dừng Khẩn Cấp
    const btnEStop = document.getElementById('pal-yp-btn-estop');
    if (btnEStop) {
      btnEStop.addEventListener('click', () => this.toggleEmergencyStop());
    }

    // 6. Nút SERVO ON READY
    const btnServo = document.getElementById('pal-yp-btn-servo-ready');
    if (btnServo) {
      btnServo.addEventListener('click', () => this.toggleServoReady());
    }

    // 7. Nút START và HOLD
    const btnStart = document.getElementById('pal-yp-btn-start');
    if (btnStart) {
      btnStart.addEventListener('click', () => this.handleStartButton());
    }

    const btnHold = document.getElementById('pal-yp-btn-hold');
    if (btnHold) {
      btnHold.addEventListener('click', () => this.handleHoldButton());
    }

    // 8. Chuyển đổi các Tab Zone 3 (JOB, VARIABLE, INOUT, ROBOT, SYS)
    (palRoot || document).querySelectorAll('.yp-main-menu-col .yp-menu-btn').forEach(btn => {
      btn.addEventListener('click', () => {
        (palRoot || document).querySelectorAll('.yp-main-menu-col .yp-menu-btn').forEach(b => b.classList.remove('active'));
        btn.classList.add('active');
        this.currentScreen = btn.dataset.screen;
        this.updateScreenZone4();
      });
    });

    // 9. Nút chuyển đổi hệ tọa độ [COORD] & thanh chọn trực tiếp 6 hệ tọa độ
    const btnCoord = document.getElementById('pal-yp-key-coord');
    if (btnCoord) {
      btnCoord.addEventListener('click', () => {
        const idx = SERIAL_COORD_MODES.indexOf(this.currentCoord);
        const nextMode = SERIAL_COORD_MODES[(idx + 1) % SERIAL_COORD_MODES.length];
        this.setCoordinateMode(nextMode);
      });
    }

    if (palRoot) {
      const btnToggleCoordPanel = palRoot.querySelector('#pal-yp-btn-toggle-coord-panel');
      if (btnToggleCoordPanel) {
        btnToggleCoordPanel.addEventListener('click', () => {
          this.showCoordSelector = !this.showCoordSelector;
          this.syncCoordToggleUI();
          this.setHumanMessage(
            this.showCoordSelector
              ? 'Đã HIỆN bảng chọn các hệ tọa độ tùy chỉnh (WORLD, BASE, TOOL, CYL, USER).'
              : 'Đã ẨN bảng chọn các hệ tọa độ tùy chỉnh (bấm [COORD] hoặc nút trên để mở lại).',
            'info'
          );
        });
      }

      palRoot.querySelectorAll('#pal-yp-coord-pill-bar .coord-pill-btn').forEach(btn => {
        btn.addEventListener('click', () => {
          this.setCoordinateMode(btn.dataset.coord);
        });
      });

      const btnGizmo = palRoot.querySelector('#pal-yp-btn-toggle-gizmo');
      if (btnGizmo) {
        btnGizmo.addEventListener('click', () => {
          this.showCoordGizmo = !this.showCoordGizmo;
          this.syncCoordToggleUI();
          this.updateCoordGizmo();
          this.app?.markSceneDirty?.();
          this.setHumanMessage(`Hiển thị trục tọa độ 3D Palletizer: ${this.showCoordGizmo ? 'BẬT' : 'ẨN'}`, 'info');
        });
      }

      const chkAutoLevel = palRoot.querySelector('#pal-yp-chk-autolevel');
      if (chkAutoLevel) {
        chkAutoLevel.addEventListener('change', () => {
          this.autoLevelJ5InJoint = chkAutoLevel.checked;
          this.setHumanMessage(`Tự động giữ bàn kẹp song song sàn (Auto J5): ${this.autoLevelJ5InJoint ? 'BẬT' : 'TẮT'}`, 'info');
        });
      }

      const syncPalUserFrame = () => {
        const iy = palRoot.querySelector('#pal-yp-uf-yaw');
        const ip = palRoot.querySelector('#pal-yp-uf-pitch');
        const ir = palRoot.querySelector('#pal-yp-uf-roll');
        this.userFrame.yaw = parseFloat(iy?.value || 0) || 0;
        this.userFrame.pitch = parseFloat(ip?.value || 0) || 0;
        this.userFrame.roll = parseFloat(ir?.value || 0) || 0;
        this.userFrame.preset = 'CUSTOM';
        palRoot.querySelectorAll('#pal-yp-user-frame-bar .uf-preset-btn').forEach(b => b.classList.remove('active'));
        this.updateCoordGizmo();
        this.app?.markSceneDirty?.();
      };

      ['#pal-yp-uf-yaw', '#pal-yp-uf-pitch', '#pal-yp-uf-roll'].forEach(sel => {
        const inp = palRoot.querySelector(sel);
        if (inp) inp.addEventListener('input', syncPalUserFrame);
      });

      palRoot.querySelectorAll('#pal-yp-user-frame-bar .uf-preset-btn').forEach(btn => {
        btn.addEventListener('click', () => {
          const presetKey = btn.dataset.preset;
          const p = USER_FRAME_PRESETS[presetKey];
          if (!p) return;
          this.userFrame = { yaw: p.yaw, pitch: p.pitch, roll: p.roll, preset: presetKey };
          const iy = palRoot.querySelector('#pal-yp-uf-yaw');
          const ip = palRoot.querySelector('#pal-yp-uf-pitch');
          const ir = palRoot.querySelector('#pal-yp-uf-roll');
          if (iy) iy.value = p.yaw;
          if (ip) ip.value = p.pitch;
          if (ir) ir.value = p.roll;
          palRoot.querySelectorAll('#pal-yp-user-frame-bar .uf-preset-btn').forEach(b => {
            b.classList.toggle('active', b.dataset.preset === presetKey);
          });
          this.updateCoordGizmo();
          this.app?.markSceneDirty?.();
          this.setHumanMessage(`User Frame UF#1 đặt theo mẫu [${p.label}] (Yaw=${p.yaw}°, Pitch=${p.pitch}°, Roll=${p.roll}°).`, 'info');
        });
      });

      const btnColMode = palRoot.querySelector('#pal-yp-btn-col-mode');
      if (btnColMode) {
        btnColMode.addEventListener('click', () => {
          const ce = this.app?.collisionEngine;
          if (!ce) return;
          const nextMode = ce.mode === 'FSU_GUARD' ? 'SHOCK_LOCK' : 'FSU_GUARD';
          ce.setMode(nextMode);
          this.setHumanMessage(`Chế độ bảo vệ va chạm Palletizer: [${nextMode}]`, 'info');
        });
      }

      const btnColReset = palRoot.querySelector('#pal-yp-btn-col-reset');
      if (btnColReset) {
        btnColReset.addEventListener('click', () => {
          this.app?.collisionEngine?.resetAlarm('palletizer');
          if (this.servoReady) this.servoOn = true;
          this.updatePendantDisplay();
          this.setHumanMessage('Đã RESET khóa va chạm Robot Palletizer. Có thể Jog lùi ra an toàn!', 'success');
        });
      }

      const btnColZones = palRoot.querySelector('#pal-yp-btn-col-zones');
      if (btnColZones) {
        btnColZones.addEventListener('click', () => {
          const ce = this.app?.collisionEngine;
          if (!ce) return;
          ce.setSafetyZonesVisible(!ce.showSafetyZones);
        });
      }

      this.syncCollisionStrip();
    }

    // 10. Điều chỉnh tốc độ Jog (FAST, SLOW, HIGH SPEED)
    const btnFast = document.getElementById('pal-yp-key-spd-fast');
    if (btnFast) {
      btnFast.addEventListener('click', () => {
        const order = ['INCH', 'LOW', 'MED', 'HIGH'];
        const idx = order.indexOf(this.jogSpeedMode);
        if (idx < order.length - 1) {
          this.jogSpeedMode = order[idx + 1];
          this.updatePendantDisplay();
        }
      });
    }

    const btnSlow = document.getElementById('pal-yp-key-spd-slow');
    if (btnSlow) {
      btnSlow.addEventListener('click', () => {
        const order = ['INCH', 'LOW', 'MED', 'HIGH'];
        const idx = order.indexOf(this.jogSpeedMode);
        if (idx > 0) {
          this.jogSpeedMode = order[idx - 1];
          this.updatePendantDisplay();
        }
      });
    }

    const btnHigh = document.getElementById('pal-yp-key-spd-high');
    if (btnHigh) {
      btnHigh.addEventListener('mousedown', () => {
        this.highSpeedActive = true;
        btnHigh.classList.add('active');
      });
      window.addEventListener('mouseup', () => {
        if (this.highSpeedActive) {
          this.highSpeedActive = false;
          btnHigh.classList.remove('active');
        }
      });
    }

    // =========================================================================
    // 11. CƠ CHẾ JOG CHUYỂN ĐỘNG MƯỢT MÀ BẰNG NHẤN & GIỮ CHUỘT TRÁI (HOLD-TO-JOG)
    // =========================================================================
    document.querySelectorAll('.pal-yp-jkey').forEach(btn => {
      const axis = parseInt(btn.dataset.axis, 10);
      const dir = parseFloat(btn.dataset.dir);

      const startJog = (e) => {
        e.preventDefault();
        if (!this.canJog()) return;

        btn.classList.add('active');
        this.activeJogKey = btn;
        
        // Bước chuyển động đầu tiên ngay khi bấm
        this.performJogStep(axis, dir);

        // Kích hoạt chu kỳ di chuyển liên tục mượt mà tần số cao (35ms ~ 28 FPS)
        if (this.activeJogInterval) clearInterval(this.activeJogInterval);
        this.activeJogInterval = setInterval(() => {
          if (!this.canJog()) {
            this.stopJog(btn);
            return;
          }
          this.performJogStep(axis, dir);
        }, 35);
      };

      const stopJogHandler = (e) => {
        e.preventDefault();
        this.stopJog(btn);
      };

      btn.addEventListener('mousedown', startJog);
      btn.addEventListener('mouseup', stopJogHandler);
      btn.addEventListener('mouseleave', stopJogHandler);
      btn.addEventListener('touchstart', startJog, { passive: false });
      btn.addEventListener('touchend', stopJogHandler, { passive: false });
    });

    // Bắt thêm sự kiện chuột nhả ra toàn màn hình để đảm bảo an toàn tuyệt đối
    window.addEventListener('mouseup', () => {
      if (this.activeJogInterval) {
        this.stopJog(this.activeJogKey);
      }
    });

    // 12. Cụm phím lập trình & thao tác: FWD, BWD, MODIFY, INSERT, DELETE, ENTER
    const btnFwd = document.getElementById('pal-yp-key-fwd');
    if (btnFwd) btnFwd.addEventListener('click', () => this.stepForwardINFORM());

    const btnBwd = document.getElementById('pal-yp-key-bwd');
    if (btnBwd) btnBwd.addEventListener('click', () => this.stepBackwardINFORM());

    const btnModify = document.getElementById('pal-yp-key-modify');
    if (btnModify) {
      btnModify.addEventListener('click', () => {
        this.pendingAction = 'MODIFY';
        btnModify.classList.add('active');
        this.setHumanMessage("[MODIFY]: Đã bật chế độ sửa. Nhấn [ENTER] để lưu tư thế 3D hiện tại vào biến điểm!", "warning");
      });
    }

    const btnEnter = document.getElementById('pal-yp-key-enter');
    if (btnEnter) {
      btnEnter.addEventListener('click', () => this.handleEnterKey());
    }

    const btnInsert = document.getElementById('pal-yp-key-insert');
    if (btnInsert) {
      btnInsert.addEventListener('click', () => this.handleInsertInstruction());
    }

    const btnDelete = document.getElementById('pal-yp-key-delete');
    if (btnDelete) {
      btnDelete.addEventListener('click', () => this.handleDeleteInstruction());
    }

    const btnCancel = document.getElementById('pal-yp-key-cancel');
    if (btnCancel) {
      btnCancel.addEventListener('click', () => {
        this.pendingAction = null;
        document.getElementById('pal-yp-key-modify')?.classList.remove('active');
        this.closeInformListModal?.();
        const se = this.app?.singularityEngine;
        if (se?.overloadLatched?.palletizer) {
          se.resetOverload('palletizer');
          this.updatePendantDisplay();
          this.setHumanMessage('Đã xóa báo lỗi [ALARM 4410] KR210. Hãy chuyển sang [JOINT] hoặc nhấn [SERVO ON READY] để tiếp tục.', 'success');
          return;
        }
        this.setHumanMessage('Đã hủy thao tác.', 'info');
      });
    }

    const btnInformList = document.getElementById('pal-yp-key-inform-list');
    if (btnInformList) {
      btnInformList.addEventListener('click', () => this.openInformListModal());
    }

    const btnCloseModal = document.getElementById('pal-yp-btn-close-modal');
    if (btnCloseModal) {
      btnCloseModal.addEventListener('click', () => this.closeInformListModal());
    }

    const btnApplyBuffer = document.getElementById('pal-yp-btn-apply-buffer');
    if (btnApplyBuffer) {
      btnApplyBuffer.addEventListener('click', () => {
        const input = document.getElementById('pal-yp-buffer-input');
        if (input) {
          this.bufferLineText = input.value.trim();
          this.setHumanMessage(`Đã cập nhật câu lệnh Buffer: ${this.bufferLineText}`, "success");
        }
      });
    }

    const btnTestStart = document.getElementById('pal-yp-key-test-start');
    if (btnTestStart) {
      btnTestStart.addEventListener('click', () => this.runTestStartINFORM());
    }

    // 13. D-Pad điều hướng dòng lệnh
    const dpadUp = document.getElementById('pal-yp-dpad-up');
    if (dpadUp) dpadUp.addEventListener('click', () => this.stepBackwardINFORM());
    const dpadDown = document.getElementById('pal-yp-dpad-down');
    if (dpadDown) dpadDown.addEventListener('click', () => this.stepForwardINFORM());

    // 14. Bàn phím số gõ nhanh vào Buffer
    (palRoot || document).querySelectorAll('.yp-num-key').forEach(k => {
      k.addEventListener('click', () => {
        const num = k.dataset.num;
        const input = document.getElementById('pal-yp-buffer-input');
        if (input) {
          input.value += num;
          this.bufferLineText = input.value;
        }
      });
    });

    // 15. Menu Bar Dropdown Actions
    const miSave = document.getElementById('pal-yp-mi-save-job');
    if (miSave) miSave.addEventListener('click', () => {
      this.saveToLocalStorage();
      this.setHumanMessage(`[SAVE]: Đã lưu thành công Job [${this.currentJobName}] & biến vị trí vào trình duyệt!`, 'success');
    });

    const miReload = document.getElementById('pal-yp-mi-reload-presets');
    if (miReload) miReload.addEventListener('click', () => {
      try { localStorage.removeItem(this.storageKey); } catch (_) {}
      if (this._defaultProjectsSnapshot) {
        this.projects = JSON.parse(JSON.stringify(this._defaultProjectsSnapshot));
      }
      if (this._defaultPosVariablesSnapshot) {
        this.posVariables = JSON.parse(JSON.stringify(this._defaultPosVariablesSnapshot));
      }
      this.selectedVarIndex = 0;
      this.currentJobName = 'PALLETIZING_AGV_CELL';
      this.currentLineIndex = 0;
      this.updateScreenZone4();
      this.setHumanMessage("Đã nạp lại toàn bộ Job & biến tọa độ P000..P014 mặc định!", "info");
    });

    const miReset = document.getElementById('pal-yp-mi-reset-standby');
    if (miReset) miReset.addEventListener('click', () => {
      if (this.robot) {
        this.robot.reset();
        this.setHumanMessage("Đã reset Robot Palletizer về tư thế an toàn Standby!", "info");
      }
    });

    const miShowDH = document.getElementById('pal-yp-mi-show-dh');
    if (miShowDH) miShowDH.addEventListener('click', () => {
      if (this.robot) {
        this.robot.setDHVisible(!this.robot.dhVisible);
        this.setHumanMessage(`Trạng thái khung tọa độ DH: ${this.robot.dhVisible ? 'BẬT' : 'TẮT'}`, 'info');
      }
    });

    const miToggleTrail = document.getElementById('pal-yp-mi-toggle-trail');
    if (miToggleTrail) miToggleTrail.addEventListener('click', () => {
      if (this.app?.toggleTrajectoryTrails) {
        const isVisible = this.app.toggleTrajectoryTrails();
        this.setHumanMessage(
          isVisible
            ? '[DISPLAY] Đã BẬT vẽ & hiển thị đồ thị quỹ đạo 3D.'
            : '[DISPLAY] Đã ẨN đồ thị quỹ đạo 3D (vẫn giữ nét đã vẽ).',
          'info'
        );
      }
    });

    const miClearTrail = document.getElementById('pal-yp-mi-clear-trail');
    if (miClearTrail) miClearTrail.addEventListener('click', () => {
      if (this.app?.clearTrajectoryTrails) {
        this.app.clearTrajectoryTrails(true);
      } else if (this.app?.trajectoryTrail) {
        this.app.trajectoryTrail.clear();
        this.app.markSceneDirty?.();
      }
      this.setHumanMessage('[DISPLAY] Đã XÓA sạch đồ thị quỹ đạo 3D để sẵn sàng vẽ lại mới.', 'success');
    });

    this.app?.syncTrailToolbarState?.();

    const miHelp = document.getElementById('pal-yp-mi-help');
    if (miHelp) {
      miHelp.addEventListener('click', () => {
        alert("HƯỚNG DẪN VẬN HÀNH ROBOT PALLETIZER KUKA KR210 / GP180 (YRC1000):\n\n" +
          "1. ĐIỀU KHIỂN BẰNG TAY (JOGGING):\n" +
          "   - Gạt Mode Switch sang [TEACH], bóp nhẹ Deadman Switch, bật [SERVO ON READY].\n" +
          "   - Nhấn và giữ phím S-, S+, L-, L+... để di chuyển mượt mà.\n\n" +
          "2. DẠY ĐIỂM & NHẬP TỌA ĐỘ (P000..P014):\n" +
          "   - Vào tab [VARIABLE], bấm [TEACH TỌA ĐỘ HIỆN TẠI] hoặc nhập số X/Y/Z/Yaw rồi bấm [LƯU TỌA ĐỘ NHẬP TAY].\n\n" +
          "3. TỰ VIẾT CODE & CHẠY TỰ ĐỘNG:\n" +
          "   - Vào [JOB / PROJ] -> bấm [SỬA CODE TỰ DO] để viết code INFORM III, sau đó gạt [PLAY] + bấm [START].");
      });
    }

    const btnLcdExpand = document.getElementById('pal-yp-btn-lcd-expand');
    if (btnLcdExpand) {
      btnLcdExpand.addEventListener('click', () => {
        this.isLcdExpanded = !this.isLcdExpanded;
        const frame = document.querySelector('#palletizer-yaskawa-teach-pendant .yp-lcd-screen-frame');
        if (frame) frame.classList.toggle('is-expanded', this.isLcdExpanded);
        btnLcdExpand.textContent = this.isLcdExpanded ? '⤡ THU GỌN' : '⤢ MỞ RỘNG';
      });
    }
  }

  stopJog(btn) {
    if (btn) btn.classList.remove('active');
    if (this.activeJogInterval) {
      clearInterval(this.activeJogInterval);
      this.activeJogInterval = null;
    }
    this.activeJogKey = null;
  }

  // ===========================================================================
  // INTERLOCK & SAFETY VALIDATION
  // ===========================================================================

  canJog() {
    if (this.eStop) {
      this.setHumanMessage("CẢNH BÁO: ĐANG DỪNG KHẨN CẤP (EMERGENCY STOP)! Xoay nút nấm sang phải để reset.", "danger");
      return false;
    }
    if (this.robotMode !== 0) { // 0 = TEACH
      this.setHumanMessage("KHÓA LIÊN ĐỘNG: Cần gạt Mode Switch sang [TEACH] để điều khiển bằng tay!", "warning");
      return false;
    }
    if (this.deadmanState !== 1) { // 1 = Light Squeeze
      this.setHumanMessage("KHÓA LIÊN ĐỘNG: Cần bóp Deadman Switch ở nấc giữa [LIGHT SQUEEZE (ON)]!", "warning");
      return false;
    }
    if (!this.servoOn) {
      this.setHumanMessage("KHÓA LIÊN ĐỘNG: Nhấn [SERVO ON READY] để bật nguồn động lực trước khi Jog!", "warning");
      return false;
    }
    return true;
  }

  setRobotMode(mode) {
    this.robotMode = mode;
    if (this.robotMode === 1 && this.servoReady) {
      this.servoOn = true;
    }
    if (this.robotMode !== 0 && this.activeJogInterval) {
      this.stopJog(this.activeJogKey);
    }
    this.updatePendantDisplay();
    const modeNames = ['TEACH (Dạy học bằng tay)', 'PLAY (Chạy tự động)', 'REMOTE (Vận hành từ xa)'];
    this.setHumanMessage(`Chế độ vận hành: ${modeNames[mode]}`, 'info');
  }

  setDeadmanState(state) {
    this.deadmanState = state;
    if (this.robotMode === 0) {
      if (this.deadmanState !== 1) {
        this.servoOn = false;
        if (this.activeJogInterval) this.stopJog(this.activeJogKey);
      } else if (this.servoReady) {
        this.servoOn = true;
      }
    }
    this.updatePendantDisplay();
    const dmNames = ['RELEASED (OFF)', 'LIGHT SQUEEZE (ON - SAFE)', 'TIGHT SQUEEZE (OFF - PANIC)'];
    const msgType = (state === 1) ? 'success' : 'warning';
    this.setHumanMessage(`Deadman Switch: ${dmNames[state]}`, msgType);
  }

  toggleEmergencyStop() {
    this.eStop = !this.eStop;
    if (this.eStop) {
      this.servoOn = false;
      this.servoReady = false;
      this.stopJobExecution();
      this.setHumanMessage("DỪNG KHẨN CẤP (EMERGENCY STOP)! Đã ngắt toàn bộ nguồn Servo của robot Palletizer.", "danger");
    } else {
      this.servoReady = true;
      if (this.robotMode === 0 && this.deadmanState === 1) {
        this.servoOn = true;
      }
      this.setHumanMessage("Đã reset nút dừng khẩn cấp. Nguồn điều khiển sẵn sàng.", "info");
    }
    this.updatePendantDisplay();
  }

  toggleServoReady() {
    if (this.eStop) {
      this.setHumanMessage("KHÔNG THỂ BẬT SERVO: Nút Dừng Khẩn Cấp (E-STOP) đang bị khóa!", "danger");
      return;
    }
    this.servoOn = !this.servoOn;
    this.servoReady = this.servoOn;
    this.updatePendantDisplay();
    this.setHumanMessage(`Nguồn Servo: ${this.servoOn ? 'BẬT (READY)' : 'TẮT (DISARMED)'}`, this.servoOn ? 'success' : 'warning');
  }

  // ===========================================================================
  // CONTINUOUS JOG MOTION IMPLEMENTATION
  // ===========================================================================

  performJogStep(axisIndex, dir) {
    if (!this.robot || !this.canJog()) return;

    const se = this.app?.singularityEngine;
    if (se && se.overloadLatched.palletizer) {
      if (this.currentCoord === 'JOINT') {
        se.resetOverload('palletizer');
        this.setHumanMessage('✅ Chế độ [JOINT] miễn nhiễm kỳ dị — thoát vùng kỳ dị KR210 êm ái!', 'success');
      } else {
        this.stopJog(this.activeJogKey);
        this.setHumanMessage(se.overloadLatched.palletizer.message, 'danger');
        return;
      }
    }

    const baseSpd = this.jogSpeeds[this.jogSpeedMode];
    const multiplier = this.highSpeedActive ? 2.5 : 1.0;

    const stepDeg = baseSpd.deg * multiplier;
    const stepM = (baseSpd.mm / 1000.0) * multiplier;

    const origQ = { ...this.robot.angles };
    let candQ = null;
    let jogRes = null;

    const applyFn = () => {
      jogRes = jogSerial6DOF(this.robot, this.currentCoord, axisIndex, dir, stepM, stepDeg, {
        userFrame: this.userFrame,
        autoLevelJ5: this.autoLevelJ5InJoint,
        singularityMode: se ? se.mode : 'REALISTIC_JERK',
        jerkPhase: se ? se.nextJerkPhase() : 1
      });
      if (!jogRes.success) return false;
      candQ = { ...this.robot.angles };
      return true;
    };

    const restoreFn = () => {
      this.robot.setJointAngles(origQ.j1, origQ.j2, origQ.j3, origQ.j4, origQ.j5, origQ.j6);
    };

    const interpFn = (t) => {
      if (!candQ) return;
      this.robot.setJointAngles(
        origQ.j1 + (candQ.j1 - origQ.j1) * t,
        origQ.j2 + (candQ.j2 - origQ.j2) * t,
        origQ.j3 + (candQ.j3 - origQ.j3) * t,
        origQ.j4 + (candQ.j4 - origQ.j4) * t,
        origQ.j5 + (candQ.j5 - origQ.j5) * t,
        origQ.j6 + (candQ.j6 - origQ.j6) * t
      );
    };

    const ce = this.app?.collisionEngine;
    if (ce) {
      const guardRes = ce.guardMove('palletizer', applyFn, restoreFn, interpFn);
      if (!guardRes.allowed) {
        if (jogRes && !jogRes.success) {
          se?.handleJogFeedback?.('palletizer', this.currentCoord, jogRes);
          this.setHumanMessage(jogRes.reason || `CẢNH BÁO: Tọa độ [${this.currentCoord}] vượt ngoài vùng làm việc an toàn của KR210!`, 'warning');
          return;
        }
        if (guardRes.latched) {
          this.servoOn = false;
          this.stopJog(this.activeJogKey);
          this.updatePendantDisplay();
        }
        this.updateLiveReadouts(axisIndex);
        this.app?.markSceneDirty?.();
        this.setHumanMessage(guardRes.message, guardRes.latched ? 'danger' : 'warning');
        return;
      }
      if (guardRes.escaping && guardRes.message) {
        this.setHumanMessage(guardRes.message, 'info');
      }
    } else {
      if (!applyFn()) {
        se?.handleJogFeedback?.('palletizer', this.currentCoord, jogRes);
        this.setHumanMessage(jogRes?.reason || `CẢNH BÁO: Tọa độ [${this.currentCoord}] vượt ngoài vùng làm việc an toàn của KR210!`, 'warning');
        return;
      }
    }

    se?.handleJogFeedback?.('palletizer', this.currentCoord, jogRes);
    const sInfo = jogRes?.singularity;
    if (sInfo?.overloadTripped) {
      this.servoOn = false;
      this.stopJog(this.activeJogKey);
      this.updatePendantDisplay();
      this.setHumanMessage(
        `🚨 [ALARM 4410 SERVO OVERLOAD] Quá tốc độ khớp [${sInfo.spikingJoints.join(',')}] gần điểm kỳ dị KR210 trong hệ [${this.currentCoord}]! Chuyển sang [JOINT] hoặc bấm [CANCEL] rồi bật [SERVO ON READY].`,
        'danger'
      );
    } else if (sInfo?.isJerking) {
      this.setHumanMessage(
        `⚠️ [CẢNH BÁO KỲ DỊ KR210] Khớp [${sInfo.spikingJoints.join(',') || 'J'}] tăng tốc đột ngột (${sInfo.peakLoadPct}%) khi chạy hệ [${this.currentCoord}]!`,
        'warning'
      );
    }

    this.updateLiveReadouts(axisIndex);
    this.app?.markSceneDirty?.();
  }

  syncCollisionStrip(hit = null) {
    const ce = this.app?.collisionEngine;
    const root = document.getElementById('palletizer-yaskawa-teach-pendant');
    if (!ce || !root) return;

    const badge = root.querySelector('#pal-yp-col-badge');
    const btnMode = root.querySelector('#pal-yp-btn-col-mode');
    const btnReset = root.querySelector('#pal-yp-btn-col-reset');
    const btnZones = root.querySelector('#pal-yp-btn-col-zones');

    const latched = ce.latchedAlarms.palletizer;
    const isShock = (ce.mode === 'SHOCK_LOCK');

    if (btnMode) {
      btnMode.textContent = isShock ? '🚨 SHOCK' : '🛡️ FSU';
      btnMode.classList.toggle('mode-shock', isShock);
    }
    if (btnZones) btnZones.classList.toggle('active', ce.showSafetyZones);
    if (btnReset) btnReset.classList.toggle('alarm-active', Boolean(latched));

    if (badge) {
      if (latched) {
        badge.className = 'col-status-badge col-badge-hit';
        badge.textContent = `🚨 KHÓA: ${latched.obstacleName}`;
      } else if (hit && hit.colliding) {
        badge.className = 'col-status-badge col-badge-hit';
        badge.textContent = `⛔ CHẶN: ${hit.obstacleName}`;
      } else {
        badge.className = 'col-status-badge col-badge-ok';
        badge.textContent = isShock ? '🚨 SHOCK LOCK: OK' : '🛡️ FSU GUARD: OK';
      }
    }
  }

  // ===========================================================================
  // ZONE 4 LCD SCREEN CONTENT RENDERING (TABS)
  // ===========================================================================

  updateScreenZone4() {
    const palRoot = document.getElementById('palletizer-yaskawa-teach-pendant');
    if (palRoot) {
      palRoot.querySelectorAll('.yp-main-menu-col .yp-menu-btn').forEach(btn => {
        btn.classList.toggle('active', btn.dataset.screen === this.currentScreen);
      });
    }

    const container = document.getElementById('pal-yp-zone4-container');
    if (!container) return;

    if (this.currentScreen === 'JOB') {
      this.renderJobScreen(container);
    } else if (this.currentScreen === 'VARIABLE') {
      this.renderVariableScreen(container);
    } else if (this.currentScreen === 'INOUT') {
      this.renderInOutScreen(container);
    } else if (this.currentScreen === 'ROBOT') {
      this.renderRobotScreen(container);
    } else if (this.currentScreen === 'SYSTEM') {
      this.renderSystemScreen(container);
    }
  }

  renderJobScreen(container) {
    const proj = this.projects[this.currentJobName];
    const instructions = proj ? proj.instructions : [];
    const isLiveTracing = (this.autoLiveLineIndex >= 0 && this.currentJobName === 'PALLETIZING_AGV_CELL' && !this.isRunningJob);

    let rowsHtml = '';
    instructions.forEach((line, idx) => {
      const isSelected = (idx === this.currentLineIndex);
      const isRunning = (this.isRunningJob && idx === this.currentLineIndex);
      const isAutoLive = (isLiveTracing && idx === this.autoLiveLineIndex);
      let cls = 'inst-default';
      if (line.startsWith('MOVJ') || line.startsWith('MOVL')) cls = 'inst-motion';
      else if (line.startsWith('DOUT') || line.startsWith('DIN') || line.startsWith('WAIT')) cls = 'inst-io';
      else if (line.startsWith('TIMER') || line.startsWith('PULSE')) cls = 'inst-timer';
      else if (line.startsWith("'") || line.startsWith("//")) cls = 'inst-comment';

      rowsHtml += `
        <tr class="yp-job-line-tr ${isSelected ? 'selected-line' : ''} ${isRunning ? 'running' : ''} ${isAutoLive ? 'auto-live' : ''}" data-idx="${idx}">
          <td class="col-cursor">${isSelected ? '►' : ''}</td>
          <td class="col-num">${String(idx).padStart(4, '0')}</td>
          <td class="col-code ${cls}">${this.escapeHtml(line)}</td>
        </tr>
      `;
    });

    container.innerHTML = `
      <div class="yp-view-header">
        <div style="display:flex; align-items:center; gap:6px; flex-wrap:wrap;">
          <span class="yp-view-title">JOB: ${this.currentJobName}</span>
          <span class="yp-group-badge">R1 (KR210)</span>
          ${isLiveTracing ? `<span class="live-trace-pill" id="pal-yp-auto-live-pill">● AUTO LIVE${this.autoLiveLabel ? `: ${this.autoLiveLabel}` : ''}</span>` : ''}
        </div>
        <div class="yp-job-actions">
          <button class="yp-action-chip" id="pal-yp-btn-toggle-raw" style="background:${this.isRawCodeMode ? '#b45309' : '#1e3a8a'}; border-color:${this.isRawCodeMode ? '#facc15' : '#60a5fa'}; color:#fff;" title="Mở trình soạn thảo nhiều dòng để tự viết/dán code INFORM III">${this.isRawCodeMode ? '📋 XEM BẢNG' : '✏️ SỬA CODE TỰ DO'}</button>
          <button class="yp-action-chip btn-primary" id="pal-yp-btn-quick-run" title="Thực thi chu trình gắp thùng lên xe AGV">⚡ CHẠY CHU TRÌNH AGV</button>
          <button class="yp-action-chip" id="pal-yp-btn-open-inform-list">➕ THÊM LỆNH</button>
          <button class="yp-action-chip" id="pal-yp-btn-fwd-step">FWD ►</button>
        </div>
      </div>

      <div class="yp-job-wrapper">
        <div class="yp-job-subtabs-nav">
          <button class="yp-subtab-btn ${this.jobSubtab === 'CONTENT' ? 'active' : ''}" data-sub="CONTENT">XEM & SỬA CODE</button>
          <button class="yp-subtab-btn ${this.jobSubtab === 'SELECT' ? 'active' : ''}" data-sub="SELECT">CHỌN JOB</button>
          <button class="yp-subtab-btn ${this.jobSubtab === 'CREATE' ? 'active' : ''}" data-sub="CREATE">TẠO JOB MỚI</button>
        </div>

        ${this.jobSubtab === 'CONTENT' ? (this.isRawCodeMode ? `
          <div class="yp-raw-editor-wrap">
            <textarea class="yp-raw-code-editor" id="pal-yp-raw-code-textarea" spellcheck="false">${this.escapeHtml(instructions.join('\n'))}</textarea>
            <div class="yp-raw-hint-bar">
              Cú pháp INFORM III (KR210): <b>MOVJ P00x VJ=50.00</b> | <b>MOVL P00x V=250.0</b> | <b>DOUT OT#(1) ON/OFF</b> (Hút) | <b>DOUT OT#(2) ON/OFF</b> (Má kẹp) | <b>TIMER T=0.2</b> | <b>WAIT IN#(2)=ON</b> | <b>PULSE OT#(3) T=0.1</b>
            </div>
            <div style="display:flex; gap:8px; justify-content:flex-end;">
              <button class="yp-action-chip" id="pal-yp-btn-raw-cancel">✕ QUAY LẠI BẢNG</button>
              <button class="yp-action-chip btn-success" id="pal-yp-btn-raw-save">💾 LƯU &amp; ÁP DỤNG CODE</button>
            </div>
          </div>
        ` : `
          <div class="yp-job-editor-view">
            <div class="yp-job-table-scroll" id="pal-yp-job-table-scroll">
              <table class="yp-job-table">
                <tbody>${rowsHtml}</tbody>
              </table>
            </div>
          </div>
        `) : this.jobSubtab === 'SELECT' ? `
          <div class="yp-job-select-view">
            <span style="font-size:11px; font-weight:800; color:#38bdf8; margin-bottom:8px;">DANH SÁCH PROJECT ĐÃ NẠP:</span>
            <div class="yp-proj-card-list">
              ${Object.keys(this.projects).map(key => {
                const p = this.projects[key];
                const isAct = (key === this.currentJobName);
                return `
                  <div class="yp-proj-card ${isAct ? 'active' : ''}" data-job="${key}">
                    <div class="proj-name">${p.name} ${isAct ? '(ĐANG MỞ)' : ''}</div>
                    <div class="proj-desc">${p.desc}</div>
                    <div class="proj-lines">${p.instructions.length} câu lệnh INFORM III</div>
                  </div>
                `;
              }).join('')}
            </div>
          </div>
        ` : `
          <div class="yp-job-create-view" style="padding:12px; display:flex; flex-direction:column; gap:10px;">
            <span style="font-size:11.5px; font-weight:800; color:#38bdf8;">TẠO CHƯƠNG TRÌNH ROBOT MỚI (NEW JOB):</span>
            <div style="display:flex; flex-direction:column; gap:4px;">
              <label style="font-size:10px; color:#cbd5e1;">TÊN JOB (IN HOA, TỐI ĐA 32 KÝ TỰ):</label>
              <input type="text" id="pal-yp-new-job-name" value="MY_NEW_PALLET_JOB" style="background:#0f172a; border:1px solid #334155; color:#facc15; padding:6px; font-family:monospace; border-radius:4px; font-weight:bold;">
            </div>
            <button class="yp-buffer-btn" id="pal-yp-btn-confirm-create-job" style="align-self:flex-start; padding:6px 14px;">TẠO JOB & MỞ SOẠN THẢO</button>
          </div>
        `}
      </div>
    `;

    // Gắn sự kiện Subtab
    container.querySelectorAll('.yp-subtab-btn').forEach(btn => {
      btn.addEventListener('click', () => {
        this.jobSubtab = btn.dataset.sub;
        this.updateScreenZone4();
      });
    });

    // Chọn dòng lệnh trong bảng
    container.querySelectorAll('.yp-job-line-tr').forEach(tr => {
      tr.addEventListener('click', () => {
        this.currentLineIndex = parseInt(tr.dataset.idx, 10);
        this.bufferLineText = instructions[this.currentLineIndex] || '';
        const bufInput = document.getElementById('pal-yp-buffer-input');
        if (bufInput) bufInput.value = this.bufferLineText;
        this.updateScreenZone4();
      });
    });

    // Chọn Project trong tab SELECT
    container.querySelectorAll('.yp-proj-card').forEach(card => {
      card.addEventListener('click', () => {
        this.currentJobName = card.dataset.job;
        this.currentLineIndex = 0;
        this.jobSubtab = 'CONTENT';
        const hdrPill = document.getElementById('pal-yp-header-active-proj');
        if (hdrPill) hdrPill.textContent = `JOB: ${this.currentJobName}`;
        this.updateScreenZone4();
        this.setHumanMessage(`Đã chuyển sang Project: [${this.currentJobName}]`, "success");
      });
    });

    // Xác nhận tạo Job mới
    const btnCreateJob = document.getElementById('pal-yp-btn-confirm-create-job');
    if (btnCreateJob) {
      btnCreateJob.addEventListener('click', () => {
        const inp = document.getElementById('pal-yp-new-job-name');
        const name = inp ? inp.value.trim().toUpperCase() : 'NEW_JOB';
        if (name) {
          this.projects[name] = {
            name,
            desc: 'Chương trình dạy điểm người dùng tùy biến',
            instructions: ['NOP', 'MOVJ P000 VJ=50.00', 'END']
          };
          this.currentJobName = name;
          this.currentLineIndex = 0;
          this.jobSubtab = 'CONTENT';
          this.saveToLocalStorage();
          const hdrPill = document.getElementById('pal-yp-header-active-proj');
          if (hdrPill) hdrPill.textContent = `JOB: ${this.currentJobName}`;
          this.updateScreenZone4();
          this.setHumanMessage(`Đã tạo thành công Job mới: [${name}]`, "success");
        }
      });
    }

    // Nút chạy nhanh chu trình
    const btnQuickRun = document.getElementById('pal-yp-btn-quick-run');
    if (btnQuickRun) {
      btnQuickRun.addEventListener('click', () => this.runPlayStartINFORM());
    }

    const btnOpenList = document.getElementById('pal-yp-btn-open-inform-list');
    if (btnOpenList) btnOpenList.addEventListener('click', () => this.openInformListModal());

    const btnFwd = document.getElementById('pal-yp-btn-fwd-step');
    if (btnFwd) btnFwd.addEventListener('click', () => this.stepForwardINFORM());

    const btnToggleRaw = document.getElementById('pal-yp-btn-toggle-raw');
    if (btnToggleRaw) {
      btnToggleRaw.addEventListener('click', () => {
        this.isRawCodeMode = !this.isRawCodeMode;
        this.updateScreenZone4();
      });
    }

    const btnRawCancel = document.getElementById('pal-yp-btn-raw-cancel');
    if (btnRawCancel) {
      btnRawCancel.addEventListener('click', () => {
        this.isRawCodeMode = false;
        this.updateScreenZone4();
      });
    }

    const btnRawSave = document.getElementById('pal-yp-btn-raw-save');
    if (btnRawSave) {
      btnRawSave.addEventListener('click', () => {
        const ta = document.getElementById('pal-yp-raw-code-textarea');
        const p = this.projects[this.currentJobName];
        if (ta && p) {
          const lines = ta.value
            .split(/\r?\n/)
            .map(l => l.trim())
            .filter(l => l.length > 0);
          p.instructions = lines.length > 0 ? lines : ['NOP', 'END'];
          if (this.currentLineIndex >= p.instructions.length) {
            this.currentLineIndex = 0;
          }
          this.isRawCodeMode = false;
          this.saveToLocalStorage();
          this.updateScreenZone4();
          this.setHumanMessage(`Đã lưu ${p.instructions.length} dòng code INFORM III vào [${this.currentJobName}]!`, "success");
        }
      });
    }
  }

  /**
   * Đồng bộ highlight dòng code khi Robot Palletizer đang chạy chu trình tự động
   */
  setAutoLiveTrace(robotState) {
    const stateToLineMap = {
      'IDLE': 3,
      'APPROACH_PICK': 5,
      'LOWER_PICK': 6,
      'CLAMPING': 7,
      'LIFT_BOX': 10,
      'SWING_TO_AGV': 11,
      'LOWER_PLACE': 12,
      'RELEASING': 13,
      'RETRACT': 16
    };
    const nextIdx = (robotState && stateToLineMap[robotState] !== undefined) ? stateToLineMap[robotState] : -1;
    this.autoLiveLineIndex = nextIdx;
    this.autoLiveLabel = robotState || '';

    if (this.isRunningJob || this.isRawCodeMode) return;

    if (this.autoLiveLineIndex >= 0 && this.currentJobName !== 'PALLETIZING_AGV_CELL') {
      this.currentJobName = 'PALLETIZING_AGV_CELL';
      const hdr = document.getElementById('pal-yp-header-active-proj');
      if (hdr) hdr.textContent = `JOB: ${this.currentJobName}`;
      if (this.currentScreen === 'JOB' && this.jobSubtab === 'CONTENT') {
        this.updateScreenZone4();
        return;
      }
    }

    const scrollBox = document.getElementById('pal-yp-job-table-scroll');
    if (!scrollBox) return;
    scrollBox.querySelectorAll('.yp-job-line-tr').forEach(row => {
      const idx = parseInt(row.dataset.idx, 10);
      const active = (this.autoLiveLineIndex >= 0 && idx === this.autoLiveLineIndex);
      row.classList.toggle('auto-live', active);
      if (active) {
        row.scrollIntoView({ block: 'nearest' });
      }
    });

    const pill = document.getElementById('pal-yp-auto-live-pill');
    if (pill) {
      if (this.autoLiveLineIndex >= 0) {
        pill.style.display = 'inline-flex';
        pill.textContent = `● AUTO LIVE${this.autoLiveLabel ? `: ${this.autoLiveLabel}` : ''}`;
      } else {
        pill.style.display = 'none';
      }
    } else if (this.autoLiveLineIndex >= 0 && this.currentScreen === 'JOB' && this.jobSubtab === 'CONTENT') {
      this.updateScreenZone4();
    }
  }

  renderVariableScreen(container) {
    const isRobot = (this.posVarFormat === 'ROBOT');
    let rowsHtml = '';

    this.posVariables.forEach((v, idx) => {
      const isSel = (idx === this.selectedVarIndex);
      let coordTxt = '';
      if (isRobot) {
        coordTxt = `X:${v.x.toFixed(3)} Y:${v.y.toFixed(3)} Z:${v.z.toFixed(3)} (Yaw:${v.rz.toFixed(1)}°)`;
      } else {
        const r = this.robot ? this.robot.pulseRatios : { j1: 1420.5, j2: 1420.5, j3: 1137.8, j4: 680.2, j5: 680.2, j6: 512.0 };
        const p1 = Math.round(v.s * r.j1);
        const p2 = Math.round(v.l * r.j2);
        const p3 = Math.round(v.u * r.j3);
        coordTxt = `P1:${p1} P2:${p2} P3:${p3} pls`;
      }

      rowsHtml += `
        <tr class="yp-var-tr ${isSel ? 'selected-var' : ''}" data-idx="${idx}">
          <td class="col-vid">${v.id}</td>
          <td class="col-vname"><b>${v.name}</b><br><span style="font-size:9.5px; color:#94a3b8;">${v.desc}</span></td>
          <td class="col-vdata">${coordTxt}</td>
        </tr>
      `;
    });

    const curV = this.posVariables[this.selectedVarIndex] || this.posVariables[0];
    const optionsHtml = this.posVariables.map((item, idx) =>
      `<option value="${idx}" ${idx === this.selectedVarIndex ? 'selected' : ''}>${item.id} — ${item.name}</option>`
    ).join('');

    container.innerHTML = `
      <div class="yp-view-header">
        <div style="display:flex; align-items:center; gap:8px;">
          <span class="yp-view-title">BIẾN VỊ TRÍ (${this.posVariables.length} ĐIỂM)</span>
          <span class="yp-group-badge">P000..Pnnn</span>
        </div>
        <div style="display:flex; gap:6px;">
          <button class="yp-action-chip ${isRobot ? 'btn-primary' : ''}" id="pal-yp-btn-fmt-robot">ROBOT (m/deg)</button>
          <button class="yp-action-chip ${!isRobot ? 'btn-primary' : ''}" id="pal-yp-btn-fmt-pulse">PULSE (Xung)</button>
        </div>
      </div>

      <div class="yp-var-wrapper">
        <div class="yp-var-list-scroll">
          <table class="yp-var-table">
            <thead>
              <tr>
                <th style="width:48px;">ID</th>
                <th>TÊN VỊ TRÍ & MÔ TẢ</th>
                <th style="width:230px;">TỌA ĐỘ LƯU TRỮ</th>
              </tr>
            </thead>
            <tbody>${rowsHtml}</tbody>
          </table>
        </div>

        <div class="yp-var-detail-pane">
          <!-- Variable Selector & CRUD Manager Bar -->
          <div class="yp-var-selector-bar">
            <div class="yp-var-selector-row">
              <button type="button" class="yp-var-mini-btn" id="pal-yp-var-prev" title="Biến trước">◀</button>
              <select class="yp-var-select" id="pal-yp-var-select" title="Chọn biến đích để lưu/sửa tọa độ">${optionsHtml}</select>
              <button type="button" class="yp-var-mini-btn" id="pal-yp-var-next" title="Biến kế tiếp">▶</button>
              <input type="text" class="yp-var-name-input" id="pal-yp-var-name-inp" value="${this.escapeHtml(curV.name)}" title="Tên biến">
              <button type="button" class="yp-var-mini-btn" id="pal-yp-var-rename">💾 Đổi tên</button>
            </div>
            <div class="yp-var-btn-row">
              <button type="button" class="yp-var-mini-btn btn-add" id="pal-yp-var-add">➕ THÊM BIẾN MỚI</button>
              <button type="button" class="yp-var-mini-btn btn-add" id="pal-yp-var-add-3d" title="Tạo biến P mới và bắt ngay tọa độ 3D hiện tại của KR210">⚡ TẠO BIẾN MỚI TỪ 3D</button>
              <button type="button" class="yp-var-mini-btn" id="pal-yp-var-up" title="Đưa lên">▲ LÊN</button>
              <button type="button" class="yp-var-mini-btn" id="pal-yp-var-down" title="Đưa xuống">▼ XUỐNG</button>
              <button type="button" class="yp-var-mini-btn btn-del" id="pal-yp-var-del" title="Xóa biến đang chọn">🗑️ XÓA</button>
            </div>
          </div>

          <div class="yp-var-storage-note">
            Đích lưu hiện tại: <b>${curV.id} (${this.escapeHtml(curV.name)})</b> — tự lưu vào bộ nhớ biến &amp; trình duyệt. Dùng <b>MOVJ ${curV.id}</b> / <b>MOVL ${curV.id}</b> trong JOB <b>${this.currentJobName}</b>.
          </div>

          <div style="display:flex; justify-content:space-between; align-items:center; flex-wrap:wrap; gap:6px;">
            <span style="font-size:11px; font-weight:800; color:#facc15;">CHI TIẾT: ${curV.id} - ${this.escapeHtml(curV.name)}</span>
            <div style="display:flex; gap:4px; flex-wrap:wrap;">
              <button class="yp-action-chip btn-success" id="pal-yp-btn-teach-pose" title="Lấy tọa độ 3D hiện tại của robot lưu vào biến này">📌 TEACH 3D VÀO ${curV.id}</button>
              <button class="yp-action-chip btn-primary" id="pal-yp-btn-fwd-pos" title="Điều khiển robot di chuyển tới tọa độ của biến này">▶ FWD TỚI ${curV.id}</button>
            </div>
          </div>

          <div style="display:grid; grid-template-columns:repeat(6, minmax(0, 1fr)); gap:4px; margin-top:4px; font-family:monospace; font-size:10px;">
            <div class="yp-cbox"><span>S (J1):</span><b>${curV.s.toFixed(1)}°</b></div>
            <div class="yp-cbox"><span>L (J2):</span><b>${curV.l.toFixed(1)}°</b></div>
            <div class="yp-cbox"><span>U (J3):</span><b>${curV.u.toFixed(1)}°</b></div>
            <div class="yp-cbox"><span>R (J4):</span><b>${curV.r.toFixed(1)}°</b></div>
            <div class="yp-cbox"><span>B (J5):</span><b>${curV.b.toFixed(1)}°</b></div>
            <div class="yp-cbox"><span>T (J6):</span><b>${curV.t.toFixed(1)}°</b></div>
          </div>

          <div class="yp-method-section" style="margin-top:4px; padding:6px 8px;">
            <span class="yp-method-label" style="margin-bottom:4px;">NHẬP TỌA ĐỘ THỦ CÔNG CHO ${curV.id} (MÉT / ĐỘ):</span>
            <div style="display:grid; grid-template-columns:repeat(4, minmax(0, 1fr)); gap:6px;">
              <div class="yp-input-item"><span>TCP X (m):</span><input type="number" step="0.02" id="pal-yp-inp-x" value="${curV.x.toFixed(3)}"></div>
              <div class="yp-input-item"><span>TCP Y (m):</span><input type="number" step="0.02" id="pal-yp-inp-y" value="${curV.y.toFixed(3)}"></div>
              <div class="yp-input-item"><span>TCP Z (m):</span><input type="number" step="0.02" id="pal-yp-inp-z" value="${curV.z.toFixed(3)}"></div>
              <div class="yp-input-item"><span>Yaw Rz (°):</span><input type="number" step="5" id="pal-yp-inp-rz" value="${(curV.rz || 0).toFixed(1)}"></div>
            </div>
            <button class="yp-action-chip btn-primary" id="pal-yp-btn-save-manual" style="width:100%; margin-top:6px; height:28px;">💾 LƯU TỌA ĐỘ NHẬP TAY VÀO ${curV.id}</button>
          </div>

          <div style="display:grid; grid-template-columns:1fr 1fr; gap:6px;">
            <button class="yp-action-chip" id="pal-yp-btn-insert-movj" style="background:#0f3a5c; border-color:#38bdf8;">➕ CHÈN MOVJ ${curV.id} VÀO JOB</button>
            <button class="yp-action-chip" id="pal-yp-btn-insert-movl" style="background:#0f3a5c; border-color:#38bdf8;">➕ CHÈN MOVL ${curV.id} VÀO JOB</button>
          </div>
        </div>
      </div>
    `;

    container.querySelectorAll('.yp-var-tr').forEach(tr => {
      tr.addEventListener('click', () => {
        this.selectedVarIndex = parseInt(tr.dataset.idx, 10);
        this.updateScreenZone4();
      });
    });

    const selEl = document.getElementById('pal-yp-var-select');
    if (selEl) selEl.addEventListener('change', () => {
      this.selectedVarIndex = parseInt(selEl.value, 10) || 0;
      this.updateScreenZone4();
    });

    const btnPrev = document.getElementById('pal-yp-var-prev');
    if (btnPrev) btnPrev.addEventListener('click', () => {
      this.selectedVarIndex = (this.selectedVarIndex - 1 + this.posVariables.length) % this.posVariables.length;
      this.updateScreenZone4();
    });

    const btnNext = document.getElementById('pal-yp-var-next');
    if (btnNext) btnNext.addEventListener('click', () => {
      this.selectedVarIndex = (this.selectedVarIndex + 1) % this.posVariables.length;
      this.updateScreenZone4();
    });

    const btnRename = document.getElementById('pal-yp-var-rename');
    if (btnRename) btnRename.addEventListener('click', () => {
      this.renameSelectedVariable(document.getElementById('pal-yp-var-name-inp')?.value);
    });

    const btnAdd = document.getElementById('pal-yp-var-add');
    if (btnAdd) btnAdd.addEventListener('click', () => this.addNewVariable(false));

    const btnAdd3d = document.getElementById('pal-yp-var-add-3d');
    if (btnAdd3d) btnAdd3d.addEventListener('click', () => this.addNewVariable(true));

    const btnUp = document.getElementById('pal-yp-var-up');
    if (btnUp) btnUp.addEventListener('click', () => this.moveSelectedVariableOrder(-1));

    const btnDown = document.getElementById('pal-yp-var-down');
    if (btnDown) btnDown.addEventListener('click', () => this.moveSelectedVariableOrder(1));

    const btnDel = document.getElementById('pal-yp-var-del');
    if (btnDel) btnDel.addEventListener('click', () => this.deleteSelectedVariable());

    const btnFmtRobot = document.getElementById('pal-yp-btn-fmt-robot');
    if (btnFmtRobot) btnFmtRobot.addEventListener('click', () => {
      this.posVarFormat = 'ROBOT';
      this.updateScreenZone4();
    });

    const btnFmtPulse = document.getElementById('pal-yp-btn-fmt-pulse');
    if (btnFmtPulse) btnFmtPulse.addEventListener('click', () => {
      this.posVarFormat = 'PULSE';
      this.updateScreenZone4();
    });

    const btnTeach = document.getElementById('pal-yp-btn-teach-pose');
    if (btnTeach) btnTeach.addEventListener('click', () => this.teachCurrentPoseToSelectedVar());

    const btnFwdPos = document.getElementById('pal-yp-btn-fwd-pos');
    if (btnFwdPos) btnFwdPos.addEventListener('click', () => this.moveArmToSelectedVariable());

    const btnInsMovj = document.getElementById('pal-yp-btn-insert-movj');
    if (btnInsMovj) btnInsMovj.addEventListener('click', () => this.insertMoveToSelectedVarInJob('MOVJ'));

    const btnInsMovl = document.getElementById('pal-yp-btn-insert-movl');
    if (btnInsMovl) btnInsMovl.addEventListener('click', () => this.insertMoveToSelectedVarInJob('MOVL'));

    const btnSaveManual = document.getElementById('pal-yp-btn-save-manual');
    if (btnSaveManual) {
      btnSaveManual.addEventListener('click', () => {
        const nx = parseFloat(document.getElementById('pal-yp-inp-x')?.value);
        const ny = parseFloat(document.getElementById('pal-yp-inp-y')?.value);
        const nz = parseFloat(document.getElementById('pal-yp-inp-z')?.value);
        const nrz = parseFloat(document.getElementById('pal-yp-inp-rz')?.value) || 0;
        if (!Number.isFinite(nx) || !Number.isFinite(ny) || !Number.isFinite(nz)) {
          this.setHumanMessage("Tọa độ nhập tay không hợp lệ!", "warning");
          return;
        }
        if (this.robot && typeof this.robot.solveIK === 'function') {
          const ik = this.robot.solveIK({ x: nx, y: ny, z: nz }, nrz);
          if (!ik) {
            this.setHumanMessage(`[NGOÀI TẦM VỚI KR210]: Không tìm được nghiệm IK cho (${nx.toFixed(2)}, ${ny.toFixed(2)}, ${nz.toFixed(2)}) — chưa lưu vào ${curV.id}!`, "danger");
            return;
          }
          curV.s = Number(ik.j1.toFixed(2));
          curV.l = Number(ik.j2.toFixed(2));
          curV.u = Number(ik.j3.toFixed(2));
          curV.r = Number(ik.j4.toFixed(2));
          curV.b = Number(ik.j5.toFixed(2));
          curV.t = Number(ik.j6.toFixed(2));
        }
        curV.x = Number(nx.toFixed(3));
        curV.y = Number(ny.toFixed(3));
        curV.z = Number(nz.toFixed(3));
        curV.rz = Number(nrz.toFixed(1));
        this.saveToLocalStorage();
        this.updateScreenZone4();
        this.setHumanMessage(`[ĐÃ LƯU VÀO ${curV.id} (${curV.name})] X=${curV.x}, Y=${curV.y}, Z=${curV.z} m, Yaw=${curV.rz}° (dùng MOVJ/MOVL ${curV.id} để gọi).`, "success");
      });
    }
  }

  renderInOutScreen(container) {
    const isVac = this.robot ? this.robot.vacuumActive : false;
    const isClamped = this.robot ? (this.robot.clampTargetOffset < 0.16) : false;
    const isAgvReady = this.app.agvController ? (this.app.agvController.state === 'READY_FOR_LOADING') : true;

    container.innerHTML = `
      <div class="yp-view-header">
        <span class="yp-view-title">BẢNG ĐIỀU KHIỂN & GIÁM SÁT DIGITAL I/O (TRẠM PALLETIZER & AGV)</span>
        <span class="yp-group-badge">YASKAWA GENERAL PURPOSE I/O</span>
      </div>

      <div class="yp-io-wrapper" style="display:grid; grid-template-columns:1fr 1fr; gap:10px; padding:8px;">
        
        <!-- OUTPUTS COLUMN -->
        <div class="yp-io-col">
          <span style="font-size:11px; font-weight:800; color:#38bdf8; margin-bottom:6px; display:block;">OUTPUTS (OUT#0001..OUT#0005)</span>
          
          <div class="yp-io-row">
            <div>
              <b>OUT#0001</b>
              <div style="font-size:10px; color:#cbd5e1;">Giác hút chân không (-82 kPa)</div>
            </div>
            <button class="yp-io-btn ${isVac ? 'btn-active' : ''}" id="pal-yp-io-out1">
              ${isVac ? 'BẬT (-82kPa)' : 'TẮT (0kPa)'}
            </button>
          </div>

          <div class="yp-io-row">
            <div>
              <b>OUT#0002</b>
              <div style="font-size:10px; color:#cbd5e1;">Má kẹp khí nén (Side Clamps)</div>
            </div>
            <button class="yp-io-btn ${isClamped ? 'btn-active' : ''}" id="pal-yp-io-out2">
              ${isClamped ? 'KẸP (284mm)' : 'MỞ (390mm)'}
            </button>
          </div>

          <div class="yp-io-row">
            <div>
              <b>OUT#0003</b>
              <div style="font-size:10px; color:#cbd5e1;">Xung báo bốc xong 1 thùng (Cycle Done)</div>
            </div>
            <span style="font-size:10px; font-weight:bold; color:#94a3b8;">READY</span>
          </div>

          <div class="yp-io-row">
            <div>
              <b>OUT#0004</b>
              <div style="font-size:10px; color:#cbd5e1;">Lệnh gọi AGV xuất phát (Dispatch)</div>
            </div>
            <button class="yp-io-btn" id="pal-yp-io-out4">YÊU CẦU ĐI</button>
          </div>

          <div class="yp-io-row">
            <div>
              <b>OUT#0005</b>
              <div style="font-size:10px; color:#cbd5e1;">Đèn tháp trạng thái trạm (Tower Lamp)</div>
            </div>
            <span style="font-size:10px; font-weight:bold; color:#4ade80;">ON (GREEN)</span>
          </div>
        </div>

        <!-- INPUTS COLUMN -->
        <div class="yp-io-col">
          <span style="font-size:11px; font-weight:800; color:#facc15; margin-bottom:6px; display:block;">INPUTS (IN#0001..IN#0005)</span>
          
          <div class="yp-io-row">
            <div>
              <b>IN#0001</b>
              <div style="font-size:10px; color:#cbd5e1;">Cảm biến quang DI_15 (Cuối Băng tải 3)</div>
            </div>
            <span class="yp-status-chip chip-on">ON (DETECTED)</span>
          </div>

          <div class="yp-io-row">
            <div>
              <b>IN#0002</b>
              <div style="font-size:10px; color:#cbd5e1;">Cảm biến xe AGV đỗ đúng trạm</div>
            </div>
            <span class="yp-status-chip ${isAgvReady ? 'chip-on' : 'chip-off'}">
              ${isAgvReady ? 'ON (DOCK OK)' : 'OFF (MOVING)'}
            </span>
          </div>

          <div class="yp-io-row">
            <div>
              <b>IN#0003</b>
              <div style="font-size:10px; color:#cbd5e1;">Cảm biến áp suất chân không (-70 kPa)</div>
            </div>
            <span class="yp-status-chip ${isVac ? 'chip-on' : 'chip-off'}">
              ${isVac ? 'ON (PRESSURE OK)' : 'OFF (ATM)'}
            </span>
          </div>

          <div class="yp-io-row">
            <div>
              <b>IN#0004</b>
              <div style="font-size:10px; color:#cbd5e1;">Cảm biến hành trình kẹp má hoàn tất</div>
            </div>
            <span class="yp-status-chip ${isClamped ? 'chip-on' : 'chip-off'}">
              ${isClamped ? 'ON (CLAMPED)' : 'OFF (OPEN)'}
            </span>
          </div>

          <div class="yp-io-row">
            <div>
              <b>IN#0005</b>
              <div style="font-size:10px; color:#cbd5e1;">Cảm biến tải Pallet xe AGV</div>
            </div>
            <span style="font-size:10px; font-weight:bold; color:#38bdf8;">
              ${this.app.agvController ? `${this.app.agvController.currentPayloadCount || 0} / 12 THÙNG` : '0 / 12'}
            </span>
          </div>
        </div>

      </div>
    `;

    // Toggle chân không thủ công
    const btnVac = document.getElementById('pal-yp-io-out1');
    if (btnVac) {
      btnVac.addEventListener('click', () => {
        if (!this.robot) return;
        this.robot.setVacuum(!this.robot.vacuumActive);
        this.updateScreenZone4();
        this.setHumanMessage(`Giác hút chân không: ${this.robot.vacuumActive ? 'BẬT (-82 kPa)' : 'TẮT'}`, 'info');
      });
    }

    // Toggle má kẹp thủ công
    const btnClamp = document.getElementById('pal-yp-io-out2');
    if (btnClamp) {
      btnClamp.addEventListener('click', () => {
        if (!this.robot) return;
        const willClamp = (this.robot.clampTargetOffset > 0.16);
        this.robot.setClamps(willClamp);
        this.updateScreenZone4();
        this.setHumanMessage(`Má kẹp khí nén: ${willClamp ? 'KẸP KHÍT (284mm)' : 'MỞ RỘNG (390mm)'}`, 'info');
      });
    }

    // Gọi AGV xuất phát
    const btnAgv = document.getElementById('pal-yp-io-out4');
    if (btnAgv) {
      btnAgv.addEventListener('click', () => {
        if (this.app.agvController) {
          this.app.agvController.dispatchToWarehouse();
          this.setHumanMessage("Đã phát lệnh điều xe AGV chuyển hàng vào kho!", "success");
        }
      });
    }
  }

  renderRobotScreen(container) {
    const a = this.robot ? this.robot.angles : { j1:0, j2:0, j3:0, j4:0, j5:0, j6:0 };
    const tcp = this.robot ? this.robot.getCurrentTCPWorld() : new THREE.Vector3();
    const yaw = a.j1 + a.j6;
    const r = this.robot ? this.robot.pulseRatios : { j1: 1420.5, j2: 1420.5, j3: 1137.8, j4: 680.2, j5: 680.2, j6: 512.0 };

    container.innerHTML = `
      <div class="yp-view-header">
        <span class="yp-view-title">GIÁM SÁT ĐỘNG HỌC & ENCODER (KUKA KR210 R2700-2 / GP180)</span>
        <span class="yp-group-badge">R1 AXIS MONITOR</span>
      </div>

      <div class="yp-robot-view" style="padding:10px; display:flex; flex-direction:column; gap:10px;">
        <span style="font-size:10.5px; font-weight:800; color:#38bdf8;">1. GÓC KHỚP THỜI GIAN THỰC (JOINT ANGLES & LIMITS):</span>
        <div class="yp-coord-grid">
          <div class="yp-cbox"><span>J1(S) Base:</span><b id="pal-yp-deg-j1">${a.j1.toFixed(2)}°</b></div>
          <div class="yp-cbox"><span>J2(L) Lower:</span><b id="pal-yp-deg-j2">${a.j2.toFixed(2)}°</b></div>
          <div class="yp-cbox"><span>J3(U) Upper:</span><b id="pal-yp-deg-j3">${a.j3.toFixed(2)}°</b></div>
          <div class="yp-cbox"><span>J4(R) Roll:</span><b id="pal-yp-deg-j4">${a.j4.toFixed(2)}°</b></div>
          <div class="yp-cbox"><span>J5(B) Pitch:</span><b id="pal-yp-deg-j5">${a.j5.toFixed(2)}°</b></div>
          <div class="yp-cbox"><span>J6(T) Flange:</span><b id="pal-yp-deg-j6">${a.j6.toFixed(2)}°</b></div>
        </div>

        <span style="font-size:10.5px; font-weight:800; color:#facc15;">2. TỌA ĐỘ ĐỀ-CÁC ĐẦU GẮP TCP (BASE CARTESIAN WORLD):</span>
        <div class="yp-coord-grid" style="grid-template-columns:repeat(4, 1fr);">
          <div class="yp-cbox"><span>TCP X:</span><b id="pal-yp-val-tcpx">${tcp.x.toFixed(4)} m</b></div>
          <div class="yp-cbox"><span>TCP Y (Độ cao):</span><b id="pal-yp-val-tcpy">${tcp.y.toFixed(4)} m</b></div>
          <div class="yp-cbox"><span>TCP Z:</span><b id="pal-yp-val-tcpz">${tcp.z.toFixed(4)} m</b></div>
          <div class="yp-cbox"><span>YAW (Định hướng):</span><b id="pal-yp-val-tcpyaw">${yaw.toFixed(2)}°</b></div>
        </div>

        <span style="font-size:10.5px; font-weight:800; color:#a7f3d0;">3. XUNG QUANG ENCODER ĐỘNG CƠ SERVO (ABSOLUTE PULSES):</span>
        <div class="yp-coord-grid">
          <div class="yp-cbox"><span>PLS S:</span><b>${Math.round(a.j1 * r.j1)} pls</b></div>
          <div class="yp-cbox"><span>PLS L:</span><b>${Math.round(a.j2 * r.j2)} pls</b></div>
          <div class="yp-cbox"><span>PLS U:</span><b>${Math.round(a.j3 * r.j3)} pls</b></div>
          <div class="yp-cbox"><span>PLS R:</span><b>${Math.round(a.j4 * r.j4)} pls</b></div>
          <div class="yp-cbox"><span>PLS B:</span><b>${Math.round(a.j5 * r.j5)} pls</b></div>
          <div class="yp-cbox"><span>PLS T:</span><b>${Math.round(a.j6 * r.j6)} pls</b></div>
        </div>
      </div>
    `;
  }

  renderSystemScreen(container) {
    container.innerHTML = `
      <div class="yp-view-header">
        <span class="yp-view-title">THÔNG TIN BỘ ĐIỀU KHIỂN YRC1000 & ROBOT KUKA KR210 R2700-2</span>
        <span class="yp-group-badge">SYSTEM INFO</span>
      </div>

      <div class="yp-sys-view" style="padding:10px;">
        <div class="yp-sys-list">
          <div><span>Hãng sản xuất / Robot Type:</span><b>KUKA KR210 R2700-2 (YRC1000 CTRL)</b></div>
          <div><span>Tải trọng nâng danh định (Payload):</span><b>120 kg (Max 180 kg)</b></div>
          <div><span>Tầm với ngang tối đa (Max Reach):</span><b>2702 mm (R_max)</b></div>
          <div><span>Bộ điều khiển (Robot Controller):</span><b>YASKAWA YRC1000 Heavy Duty Cabinet</b></div>
          <div><span>Ứng dụng chính (Application):</span><b>High-Speed Carton Box Palletizing & AGV Docking</b></div>
          <div><span>Cơ cấu đầu gắp (End-Effector):</span><b>4 giác hút chân không + 2 má kẹp khí nén song song</b></div>
          <div><span>Ngôn ngữ lập trình:</span><b>INFORM III (Job / Macro Language)</b></div>
          <div><span>Chu kỳ gắp đặt tiêu chuẩn (Cycle Time):</span><b>2.8 giây / thùng carton 15kg</b></div>
          <div><span>Mã lỗi hiện tại (Alarm Code):</span><b style="color:#4ade80;">ALARM 0000 (HỆ THỐNG HOẠT ĐỘNG TỐT)</b></div>
        </div>
      </div>
    `;
  }

  // ===========================================================================
  // INFORM III CODE EXECUTION ENGINE & STEPPING
  // ===========================================================================

  async stepForwardINFORM() {
    if (!this.canJog() && this.robotMode === 0) return;

    if (this.currentScreen === 'JOB') {
      const instructions = this.getCurrentInstructions();
      if (this.currentLineIndex >= instructions.length) {
        this.currentLineIndex = 0;
      }

      const line = instructions[this.currentLineIndex];
      this.updateScreenZone4();
      this.setHumanMessage(`[FWD DÒNG ${this.currentLineIndex}]: ${line}`, 'info');

      await this.executeInformLine(line);
      this.currentLineIndex++;
      if (this.currentLineIndex >= instructions.length) {
        this.currentLineIndex = 0;
      }
      this.updateScreenZone4();
    } else if (this.currentScreen === 'VARIABLE') {
      await this.moveArmToSelectedVariable();
    }
  }

  stepBackwardINFORM() {
    if (this.currentLineIndex > 0) {
      this.currentLineIndex--;
      this.updateScreenZone4();
      const instructions = this.getCurrentInstructions();
      this.setHumanMessage(`[BWD DÒNG ${this.currentLineIndex}]: ${instructions[this.currentLineIndex]}`, 'info');
    }
  }

  async runTestStartINFORM() {
    if (this.isRunningJob) return;
    this.isRunningJob = true;
    this.jobAborted = false;
    this.setHumanMessage(`[TEST START] Đang chạy thử Project [${this.currentJobName}] trong chế độ TEACH...`, "warning");

    const instructions = this.getCurrentInstructions();
    try {
      while (this.currentLineIndex < instructions.length && !this.jobAborted) {
        const line = instructions[this.currentLineIndex];
        this.updateScreenZone4();
        await this.executeInformLine(line);
        this.currentLineIndex++;
        await new Promise(r => setTimeout(r, 60));
      }
    } catch (err) {
      console.error("Test start error:", err);
    } finally {
      this.isRunningJob = false;
      this.updateScreenZone4();
    }
  }

  async runPlayStartINFORM() {
    if (this.isRunningJob) return;
    this.isRunningJob = true;
    this.isPaused = false;
    this.jobAborted = false;
    this.startLit = true;
    this.holdLit = false;
    this.updatePendantDisplay();
    this.setHumanMessage(`[PLAY START] Bắt đầu chạy tự động Project [${this.currentJobName}]...`, "success");

    const instructions = this.getCurrentInstructions();
    try {
      while (this.currentLineIndex < instructions.length && !this.jobAborted) {
        if (this.isPaused) {
          await new Promise(r => setTimeout(r, 100));
          continue;
        }

        const line = instructions[this.currentLineIndex];
        this.updateScreenZone4();

        const res = await this.executeInformLine(line);
        if (res && res.jumpTo) {
          const target = `*${res.jumpTo}`;
          const idx = instructions.findIndex(l => l.startsWith(target));
          if (idx !== -1) {
            this.currentLineIndex = idx;
            continue;
          }
        }

        this.currentLineIndex++;
        await new Promise(r => setTimeout(r, 60));
      }

      this.setHumanMessage(`[HOÀN TẤT] Project [${this.currentJobName}] đã thực thi thành công!`, "success");
    } catch (err) {
      console.error("Play job error:", err);
      this.setHumanMessage(`[LỖI CHƯƠNG TRÌNH]: ${err.message}`, "danger");
    } finally {
      this.isRunningJob = false;
      this.startLit = false;
      this.currentLineIndex = 0;
      this.updatePendantDisplay();
      this.updateScreenZone4();
    }
  }

  stopJobExecution() {
    this.jobAborted = true;
    this.isRunningJob = false;
    this.startLit = false;
    this.updatePendantDisplay();
  }

  /**
   * Bộ thông dịch lệnh INFORM III thực tế cho Robot Palletizer KUKA KR210 / GP180
   */
  async executeInformLine(line) {
    if (!line || line.startsWith('//') || line.startsWith("'") || line === 'NOP' || line === 'END') {
      return { success: true };
    }

    const sleep = (ms) => new Promise(res => setTimeout(res, ms));

    // 1. Lệnh MOVJ Pxxx VJ=... (Nội suy không gian khớp)
    if (line.startsWith('MOVJ')) {
      const match = line.match(/MOVJ\s+(P\d+)(?:\s+VJ=([\d.]+))?/i);
      if (match) {
        const pId = match[1].toUpperCase();
        const vj = match[2] ? parseFloat(match[2]) : 50.0;
        const v = this.posVariables.find(item => item.id === pId);

        if (v && this.robot) {
          const duration = Math.max(0.20, (100.0 / vj) * 0.40);
          await this.smoothMoveJoints({ j1: v.s, j2: v.l, j3: v.u, j4: v.r, j5: v.b, j6: v.t }, duration);
        }
      }
      return { success: true };
    }

    // 2. Lệnh MOVL Pxxx V=... (Nội suy đường thẳng Đề-các)
    if (line.startsWith('MOVL')) {
      const match = line.match(/MOVL\s+(P\d+)(?:\s+V=([\d.]+))?/i);
      if (match) {
        const pId = match[1].toUpperCase();
        const vMm = match[2] ? parseFloat(match[2]) : 250.0;
        const v = this.posVariables.find(item => item.id === pId);

        if (v && this.robot) {
          const curTCP = this.robot.getCurrentTCPWorld();
          const targetPos = new THREE.Vector3(v.x, v.y, v.z);
          const dist = curTCP.distanceTo(targetPos);
          const duration = Math.max(0.18, (dist * 1000.0) / vMm);
          await this.smoothMoveCartesian(targetPos, v.rz || 0, duration);
        }
      }
      return { success: true };
    }

    // 3. Lệnh DOUT OT#(1..5) ON / OFF
    if (line.startsWith('DOUT')) {
      const match = line.match(/DOUT\s+OT#\((\d+)\)\s+(ON|OFF)/i);
      if (match) {
        const ch = parseInt(match[1], 10);
        const st = (match[2].toUpperCase() === 'ON');

        if (ch === 1 && this.robot) {
          this.robot.setVacuum(st);
          // Nếu bật chân không khi ở gần nóc thùng Băng tải 3 -> bám dính thùng carton
          if (st) this.tryAttachCartonBox();
        } else if (ch === 2 && this.robot) {
          this.robot.setClamps(st);
          // Nếu ngắt kẹp & chân không khi đang trên Pallet AGV -> nhả thùng sang xe AGV
          if (!st) this.tryReleaseCartonBoxToAGV();
        }

        if (this.digitalOutputs[ch]) {
          this.digitalOutputs[ch].state = st;
        }
        this.updateLiveReadouts();
      }
      return { success: true };
    }

    // 4. Lệnh TIMER T=...
    if (line.startsWith('TIMER')) {
      const match = line.match(/TIMER\s+T=([\d.]+)/i);
      if (match) {
        const sec = parseFloat(match[1]);
        await sleep(sec * 1000);
      }
      return { success: true };
    }

    // 5. Lệnh PULSE OT#(x) T=...
    if (line.startsWith('PULSE')) {
      const match = line.match(/PULSE\s+OT#\((\d+)\)(?:\s+T=([\d.]+))?/i);
      if (match) {
        const ch = parseInt(match[1], 10);
        const tSec = match[2] ? parseFloat(match[2]) : 0.10;
        if (this.digitalOutputs[ch]) this.digitalOutputs[ch].state = true;
        await sleep(tSec * 1000);
        if (this.digitalOutputs[ch]) this.digitalOutputs[ch].state = false;
        this.updateLiveReadouts();
      }
      return { success: true };
    }

    // 6. Lệnh WAIT IN#(x)=ON / OFF
    if (line.startsWith('WAIT')) {
      const match = line.match(/WAIT\s+IN#\((\d+)\)=(ON|OFF)/i);
      if (match) {
        const ch = parseInt(match[1], 10);
        // Kiểm tra an toàn xe AGV hoặc cảm biến quang
        if (ch === 2 && this.app.agvController) {
          if (this.app.agvController.state !== 'READY_FOR_LOADING') {
            this.setHumanMessage("Đang chờ xe AGV đỗ vào trạm (IN#0002=ON)...", "warning");
            await sleep(500);
          }
        } else {
          await sleep(150);
        }
      }
      return { success: true };
    }

    // 7. Lệnh JUMP *LABEL
    if (line.startsWith('JUMP')) {
      const match = line.match(/JUMP\s+\*?(\w+)/i);
      if (match) {
        return { success: true, jumpTo: match[1] };
      }
    }

    return { success: true };
  }

  /**
   * Bắt thùng carton từ cuối Băng tải 3 khi giác hút áp sát
   */
  tryAttachCartonBox() {
    if (!this.robot || this.robot.heldBox || !this.app.factory) return;
    const curTCP = this.robot.getCurrentTCPWorld();

    // Kiểm tra vị trí TCP có nằm gần trạm gắp DI_15 (-3.80, 0.88, -1.45)
    if (curTCP.y <= 1.05 && curTCP.x >= -4.10) {
      let boxRecord = null;
      if (this.app.factory.cartonBoxes && this.app.factory.cartonBoxes.length > 0) {
        const idx = this.app.factory.cartonBoxes.findIndex(b => b.full && b.mesh.position.x <= -3.65);
        if (idx !== -1) {
          boxRecord = this.app.factory.cartonBoxes[idx];
          this.app.factory.cartonBoxes.splice(idx, 1);
        }
      }

      if (!boxRecord && this.app.factory.createSealedBoxMeshForAGV) {
        const demoMesh = this.app.factory.createSealedBoxMeshForAGV();
        demoMesh.position.set(-3.80, 0.72 + 0.08, -1.45);
        this.app.factory.root.add(demoMesh);
        boxRecord = {
          mesh: demoMesh,
          boxId: `BOX-${Date.now().toString().slice(-4)}`,
          full: true,
          sealed: true
        };
      }

      if (boxRecord && this.robot.tcpMarker) {
        this.robot.tcpMarker.add(boxRecord.mesh);
        boxRecord.mesh.position.set(0, -0.08, 0);
        boxRecord.mesh.rotation.set(0, 0, 0);
        this.robot.heldBox = boxRecord.mesh;
        this.setHumanMessage(`[I/O] Giác hút đã bám dính chắc chắn thùng carton [${boxRecord.boxId}]!`, 'success');
      }
    }
  }

  /**
   * Nhả thùng carton sang mặt Pallet xe AGV
   */
  tryReleaseCartonBoxToAGV() {
    if (!this.robot || !this.robot.heldBox || !this.app.factory) return;
    const curTCP = this.robot.getCurrentTCPWorld();

    // Kiểm tra vị trí TCP có nằm phía trên xe AGV (X <= -4.70)
    if (curTCP.x <= -4.60) {
      const placedMesh = this.robot.heldBox;
      const targetParent = this.app.factory.agvPayloadGroup || this.app.factory.agvGroup;
      if (targetParent) {
        targetParent.attach(placedMesh);
      }

      if (this.app.agvController) {
        const slotIdx = this.app.agvController.currentPayloadCount || 0;
        this.app.agvController.confirmBoxPlaced(placedMesh, slotIdx);
      }

      this.robot.heldBox = null;
      this.setHumanMessage("[I/O] Đã hạ và xếp thùng hoàn tất lên Pallet xe AGV!", 'success');
    }
  }

  /**
   * Di chuyển mượt nội suy góc khớp (MOVJ Quintic Smoothstep)
   */
  async smoothMoveJoints(targetQ, duration = 0.5) {
    if (!this.robot) return;
    const startQ = { ...this.robot.angles };
    const startTime = performance.now();
    const durMs = Math.max(80, duration * 1000);

    return new Promise(resolve => {
      const step = (now) => {
        if (this.jobAborted || !this.servoOn) {
          resolve();
          return;
        }
        const elapsed = (now - startTime) / durMs;
        const t = Math.min(1.0, Math.max(0.0, elapsed));
        // Quintic smoothstep: 10*t^3 - 15*t^4 + 6*t^5
        const s = 10 * Math.pow(t, 3) - 15 * Math.pow(t, 4) + 6 * Math.pow(t, 5);

        const j1 = THREE.MathUtils.lerp(startQ.j1, targetQ.j1, s);
        const j2 = THREE.MathUtils.lerp(startQ.j2, targetQ.j2, s);
        const j3 = THREE.MathUtils.lerp(startQ.j3, targetQ.j3, s);
        const j4 = THREE.MathUtils.lerp(startQ.j4, targetQ.j4, s);
        const j5 = THREE.MathUtils.lerp(startQ.j5, targetQ.j5, s);
        const j6 = THREE.MathUtils.lerp(startQ.j6, targetQ.j6, s);

        this.robot.setJointAngles(j1, j2, j3, j4, j5, j6);
        this.updateLiveReadouts();

        if (t < 1.0) {
          requestAnimationFrame(step);
        } else {
          this.robot.setJointAngles(targetQ.j1, targetQ.j2, targetQ.j3, targetQ.j4, targetQ.j5, targetQ.j6);
          this.updateLiveReadouts();
          resolve();
        }
      };
      requestAnimationFrame(step);
    });
  }

  /**
   * Di chuyển mượt nội suy đường thẳng Đề-các (MOVL Cartesian)
   */
  async smoothMoveCartesian(targetPos, targetYawDeg = 0, duration = 0.5) {
    if (!this.robot) return;
    const startPos = this.robot.getCurrentTCPWorld();
    const startYaw = this.robot.angles.j1 + this.robot.angles.j6;
    const startTime = performance.now();
    const durMs = Math.max(80, duration * 1000);

    return new Promise(resolve => {
      const step = (now) => {
        if (this.jobAborted || !this.servoOn) {
          resolve();
          return;
        }
        const elapsed = (now - startTime) / durMs;
        const t = Math.min(1.0, Math.max(0.0, elapsed));
        const s = 10 * Math.pow(t, 3) - 15 * Math.pow(t, 4) + 6 * Math.pow(t, 5);

        const curPos = new THREE.Vector3().lerpVectors(startPos, targetPos, s);
        const curYaw = THREE.MathUtils.lerp(startYaw, targetYawDeg, s);

        const ik = this.robot.solveIK(curPos, curYaw);
        if (ik) {
          this.robot.setJointAngles(ik.j1, ik.j2, ik.j3, ik.j4, ik.j5, ik.j6);
        }
        this.updateLiveReadouts();

        if (t < 1.0) {
          requestAnimationFrame(step);
        } else {
          const finalIK = this.robot.solveIK(targetPos, targetYawDeg);
          if (finalIK) {
            this.robot.setJointAngles(finalIK.j1, finalIK.j2, finalIK.j3, finalIK.j4, finalIK.j5, finalIK.j6);
          }
          this.updateLiveReadouts();
          resolve();
        }
      };
      requestAnimationFrame(step);
    });
  }

  // ===========================================================================
  // TEACHING, PERSISTENCE & VARIABLE CRUD ACTIONS
  // ===========================================================================

  saveToLocalStorage() {
    try {
      const payload = {
        posVariables: this.posVariables,
        projects: this.projects
      };
      localStorage.setItem(this.storageKey, JSON.stringify(payload));
    } catch (_) {}
  }

  loadFromLocalStorage() {
    try {
      const raw = localStorage.getItem(this.storageKey);
      if (!raw) return;
      const data = JSON.parse(raw);
      if (Array.isArray(data?.posVariables) && data.posVariables.length > 0) {
        const valid = data.posVariables.filter(v => v && typeof v.id === 'string' && Number.isFinite(v.x) && Number.isFinite(v.y) && Number.isFinite(v.z));
        if (valid.length > 0) this.posVariables = valid;
      }
      if (data?.projects && typeof data.projects === 'object') {
        for (const [k, proj] of Object.entries(data.projects)) {
          if (proj && Array.isArray(proj.instructions)) {
            this.projects[k] = proj;
          }
        }
      }
    } catch (_) {}
  }

  getNextVariableId() {
    const used = new Set(this.posVariables.map(v => v.id));
    for (let i = 0; i <= 999; i++) {
      const cand = `P${String(i).padStart(3, '0')}`;
      if (!used.has(cand)) return cand;
    }
    return `P${this.posVariables.length}`;
  }

  addNewVariable(fromCurrentPose = false) {
    const newId = this.getNextVariableId();
    let newVar;
    if (fromCurrentPose && this.robot) {
      const curQ = { ...this.robot.angles };
      const curTCP = this.robot.getCurrentTCPWorld();
      const curYaw = curQ.j1 + curQ.j6;
      newVar = {
        id: newId,
        name: `USER_${newId}`,
        desc: 'Điểm dạy mới từ tư thế 3D hiện tại',
        x: Number(curTCP.x.toFixed(3)),
        y: Number(curTCP.y.toFixed(3)),
        z: Number(curTCP.z.toFixed(3)),
        rx: 0.0,
        ry: 0.0,
        rz: Number(curYaw.toFixed(1)),
        s: curQ.j1, l: curQ.j2, u: curQ.j3, r: curQ.j4, b: curQ.j5, t: curQ.j6
      };
    } else {
      const base = this.posVariables[this.selectedVarIndex] || this.posVariables[0];
      newVar = { ...base, id: newId, name: `USER_${newId}`, desc: 'Điểm người dùng thêm mới' };
    }
    this.posVariables.push(newVar);
    this.selectedVarIndex = this.posVariables.length - 1;
    this.saveToLocalStorage();
    this.updateScreenZone4();
    this.setHumanMessage(
      `[THÊM BIẾN MỚI ${newId}] ${fromCurrentPose ? 'Đã tạo & bắt tọa độ 3D hiện tại' : 'Đã tạo biến mới'} (${newVar.x.toFixed(3)}, ${newVar.y.toFixed(3)}, ${newVar.z.toFixed(3)} m).`,
      'success'
    );
  }

  renameSelectedVariable(newName) {
    const v = this.posVariables[this.selectedVarIndex];
    if (!v) return;
    const clean = (newName || '').trim();
    if (!clean) return;
    v.name = clean;
    this.saveToLocalStorage();
    this.updateScreenZone4();
    this.setHumanMessage(`Đã đổi tên biến ${v.id} thành [${v.name}].`, 'success');
  }

  moveSelectedVariableOrder(dir) {
    const idx = this.selectedVarIndex;
    const targetIdx = idx + dir;
    if (targetIdx < 0 || targetIdx >= this.posVariables.length) return;
    const tmp = this.posVariables[idx];
    this.posVariables[idx] = this.posVariables[targetIdx];
    this.posVariables[targetIdx] = tmp;
    this.selectedVarIndex = targetIdx;
    this.saveToLocalStorage();
    this.updateScreenZone4();
    this.setHumanMessage(`Đã đổi thứ tự biến ${tmp.id} (giữ nguyên mã ${tmp.id} trong Job).`, 'info');
  }

  deleteSelectedVariable() {
    if (this.posVariables.length <= 1) {
      this.setHumanMessage("Cần giữ lại ít nhất 1 biến vị trí!", "warning");
      return;
    }
    const removed = this.posVariables.splice(this.selectedVarIndex, 1)[0];
    if (this.selectedVarIndex >= this.posVariables.length) {
      this.selectedVarIndex = this.posVariables.length - 1;
    }
    this.saveToLocalStorage();
    this.updateScreenZone4();
    this.setHumanMessage(`Đã xóa biến ${removed.id} (${removed.name}).`, 'info');
  }

  insertMoveToSelectedVarInJob(moveType = 'MOVL') {
    const v = this.posVariables[this.selectedVarIndex];
    const proj = this.projects[this.currentJobName];
    if (!v || !proj) return;
    const cmd = (moveType === 'MOVJ')
      ? `MOVJ ${v.id} VJ=50.00`
      : `MOVL ${v.id} V=250.0 PL=0`;
    const endIdx = proj.instructions.findIndex(l => l.trim().toUpperCase() === 'END');
    if (endIdx !== -1) {
      proj.instructions.splice(endIdx, 0, cmd);
    } else {
      proj.instructions.push(cmd);
    }
    this.saveToLocalStorage();
    this.setHumanMessage(`[CHÈN VÀO JOB ${this.currentJobName}] Đã thêm lệnh "${cmd}" (qua tab JOB / PROJ để xem & chạy).`, 'success');
  }

  teachCurrentPoseToSelectedVar() {
    if (!this.robot) return;
    const v = this.posVariables[this.selectedVarIndex];
    if (!v) return;

    const curQ = { ...this.robot.angles };
    const curTCP = this.robot.getCurrentTCPWorld();
    const curYaw = curQ.j1 + curQ.j6;

    v.s = curQ.j1;
    v.l = curQ.j2;
    v.u = curQ.j3;
    v.r = curQ.j4;
    v.b = curQ.j5;
    v.t = curQ.j6;

    v.x = Number(curTCP.x.toFixed(3));
    v.y = Number(curTCP.y.toFixed(3));
    v.z = Number(curTCP.z.toFixed(3));
    v.rz = Number(curYaw.toFixed(1));

    this.saveToLocalStorage();
    this.updateScreenZone4();
    this.setHumanMessage(`[ĐÃ BẮT TỌA ĐỘ VÀO ${v.id} (${v.name})] X=${v.x}, Y=${v.y}, Z=${v.z} m, Yaw=${v.rz}°!`, "success");
  }

  async moveArmToSelectedVariable() {
    if (!this.robot) return;
    const v = this.posVariables[this.selectedVarIndex];
    if (!v) return;

    this.setHumanMessage(`[FWD]: Đang di chuyển kiểm chứng tới điểm ${v.id}...`, "info");
    await this.smoothMoveJoints({ j1: v.s, j2: v.l, j3: v.u, j4: v.r, j5: v.b, j6: v.t }, 0.5);
    this.setHumanMessage(`Đã tới vị trí đích của biến điểm ${v.id}!`, "success");
  }

  handleEnterKey() {
    if (this.pendingAction === 'MODIFY') {
      this.teachCurrentPoseToSelectedVar();
      this.pendingAction = null;
      const btnModify = document.getElementById('pal-yp-key-modify');
      if (btnModify) btnModify.classList.remove('active');
    } else {
      // Áp dụng Buffer vào Job hiện tại
      this.handleInsertInstruction();
    }
  }

  handleInsertInstruction() {
    const proj = this.projects[this.currentJobName];
    if (!proj) return;
    const line = this.bufferLineText.trim();
    if (!line) return;

    proj.instructions.splice(this.currentLineIndex + 1, 0, line);
    this.currentLineIndex++;
    this.saveToLocalStorage();
    this.updateScreenZone4();
    this.setHumanMessage(`[INSERT]: Đã chèn thành công lệnh [${line}] vào dòng ${this.currentLineIndex}!`, "success");
  }

  handleDeleteInstruction() {
    const proj = this.projects[this.currentJobName];
    if (!proj || proj.instructions.length <= 1) return;

    const delLine = proj.instructions[this.currentLineIndex];
    proj.instructions.splice(this.currentLineIndex, 1);
    if (this.currentLineIndex >= proj.instructions.length) {
      this.currentLineIndex = proj.instructions.length - 1;
    }
    this.saveToLocalStorage();
    this.updateScreenZone4();
    this.setHumanMessage(`[DELETE]: Đã xóa dòng lệnh: ${delLine}`, "warning");
  }

  handleStartButton() {
    if (this.robotMode === 1) { // PLAY Mode
      this.runPlayStartINFORM();
    } else {
      this.setHumanMessage("Gạt công tắc Mode Switch sang [PLAY] để cho phép chạy tự động [START]!", "warning");
    }
  }

  handleHoldButton() {
    if (this.isRunningJob) {
      this.isPaused = !this.isPaused;
      this.holdLit = this.isPaused;
      this.updatePendantDisplay();
      this.setHumanMessage(this.isPaused ? "[HOLD]: Robot đã tạm dừng chu trình!" : "Tiếp tục chạy chu trình...", "warning");
    }
  }

  // ===========================================================================
  // INFORM LIST MODAL CATALOG
  // ===========================================================================

  openInformListModal() {
    const modal = document.getElementById('pal-yp-inform-modal');
    if (!modal) return;
    modal.style.display = 'flex';
    this.renderInformModalCmds('MOTION');

    modal.querySelectorAll('.yp-itab-btn').forEach(btn => {
      btn.addEventListener('click', () => {
        modal.querySelectorAll('.yp-itab-btn').forEach(b => b.classList.remove('active'));
        btn.classList.add('active');
        this.renderInformModalCmds(btn.dataset.it);
      });
    });
  }

  closeInformListModal() {
    const modal = document.getElementById('pal-yp-inform-modal');
    if (modal) modal.style.display = 'none';
  }

  renderInformModalCmds(category) {
    const container = document.getElementById('pal-yp-modal-cmd-list');
    if (!container) return;

    const catalog = {
      MOTION: [
        { code: 'MOVJ P000 VJ=50.00', desc: 'Di chuyển nội suy khớp đồng thời 6 trục tới P000 với tốc độ 50%' },
        { code: 'MOVJ P001 VJ=80.00', desc: 'Tiếp cận nhanh nóc thùng carton tại cữ chặn Băng tải 3' },
        { code: 'MOVL P002 V=250.0 PL=0', desc: 'Hạ thẳng đứng áp sát nóc thùng tốc độ 250 mm/s chính xác' },
        { code: 'MOVL P003 V=300.0', desc: 'Nhấc thẳng đứng thoát khỏi thành băng tải tốc độ 300 mm/s' },
        { code: 'MOVJ P004 VJ=80.00', desc: 'Xoay mâm đưa thùng sang phía trên tâm Pallet xe AGV' },
        { code: 'MOVL P005 V=250.0 PL=0', desc: 'Hạ đặt thùng xuống mặt Pallet xe AGV (Lớp 1)' },
        { code: 'MOVL P007 V=250.0 PL=0', desc: 'Hạ đặt thùng xuống lớp 2 xe AGV (Xoay 90 độ)' }
      ],
      IO: [
        { code: 'DOUT OT#(1) ON', desc: 'Bật van hút chân không (-82 kPa) giữ chặt nóc thùng' },
        { code: 'DOUT OT#(1) OFF', desc: 'Ngắt chân không nhả thùng khi đặt lên xe AGV' },
        { code: 'DOUT OT#(2) ON', desc: 'Khép chặt 2 má kẹp khí nén ôm hông thùng carton (284mm)' },
        { code: 'DOUT OT#(2) OFF', desc: 'Mở rộng 2 má kẹp khí nén (390mm) giải phóng thùng' },
        { code: 'PULSE OT#(3) T=0.10', desc: 'Phát xung 100ms báo hoàn thành 1 chu trình gắp đặt' },
        { code: 'WAIT IN#(1)=ON', desc: 'Chờ cảm biến quang DI_15 báo thùng carton đã tới cữ chặn' },
        { code: 'WAIT IN#(2)=ON', desc: 'Chờ cảm biến xác nhận xe AGV đã vào trạm đỗ an toàn' }
      ],
      FLOW: [
        { code: 'TIMER T=0.200', desc: 'Tạm dừng 200ms để áp suất chân không đạt ổn định' },
        { code: 'JUMP *START_CYCLE', desc: 'Nhảy tới nhãn bắt đầu chu trình lặp vô tận' },
        { code: 'CALL JOB:PICK_CARTON', desc: 'Gọi chương trình con gắp thùng' },
        { code: 'NOP', desc: 'Lệnh không thao tác (No Operation - điểm neo đầu Job)' },
        { code: 'END', desc: 'Kết thúc chương trình Job' }
      ]
    };

    const list = catalog[category] || [];
    container.innerHTML = list.map(item => `
      <div class="yp-cmd-choice-item" data-code="${item.code}">
        <div class="cmd-code">${item.code}</div>
        <div class="cmd-desc">${item.desc}</div>
      </div>
    `).join('');

    container.querySelectorAll('.yp-cmd-choice-item').forEach(el => {
      el.addEventListener('click', () => {
        this.bufferLineText = el.dataset.code;
        const bufInput = document.getElementById('pal-yp-buffer-input');
        if (bufInput) bufInput.value = this.bufferLineText;
        this.closeInformListModal();
        this.setHumanMessage(`Đã chọn lệnh: ${this.bufferLineText}. Bấm [INSERT] để chèn vào Job!`, "success");
      });
    });
  }

  // ===========================================================================
  // HARDWARE TELEMETRY & DISPLAY SYNC
  // ===========================================================================

  updatePendantDisplay() {
    // 1. Núm xoay Mode Switch
    const knob = document.getElementById('pal-yp-knob-indicator');
    if (knob) {
      knob.className = 'yp-rotary-knob ' + (this.robotMode === 0 ? 'pos-teach' : this.robotMode === 1 ? 'pos-play' : 'pos-remote');
    }

    // 2. Trạng thái Deadman
    const dmBadge = document.getElementById('pal-yp-deadman-state-badge');
    if (dmBadge) {
      if (this.deadmanState === 1) {
        dmBadge.className = 'yp-deadman-state-badge badge-safe';
        dmBadge.textContent = 'LIGHT SQUEEZE (ON - SAFE)';
      } else if (this.deadmanState === 0) {
        dmBadge.className = 'yp-deadman-state-badge badge-danger';
        dmBadge.textContent = 'RELEASED (OFF)';
      } else {
        dmBadge.className = 'yp-deadman-state-badge badge-danger';
        dmBadge.textContent = 'TIGHT SQUEEZE (OFF - PANIC)';
      }
    }

    const palRoot = document.getElementById('palletizer-yaskawa-teach-pendant');
    (palRoot || document).querySelectorAll('.yp-deadman-selector .yp-dm-btn').forEach(btn => {
      btn.classList.toggle('active', parseInt(btn.dataset.dm, 10) === this.deadmanState);
    });

    // 3. Đèn SERVO READY
    const ledServo = document.getElementById('pal-yp-led-servo');
    const lblServo = document.getElementById('pal-yp-lbl-servo-status');
    const icoServo = document.getElementById('pal-yp-ico-servo');
    const statLed = document.getElementById('pal-yp-stat-servo-led');
    if (ledServo) ledServo.classList.toggle('active', this.servoOn);
    if (lblServo) lblServo.textContent = `SERVO: ${this.servoOn ? 'ON' : 'OFF'}`;
    if (icoServo) icoServo.classList.toggle('active', this.servoOn);
    if (statLed) statLed.classList.toggle('on', this.servoOn);

    // 4. Nút Dừng khẩn cấp E-STOP
    const btnEstop = document.getElementById('pal-yp-btn-estop');
    if (btnEstop) btnEstop.classList.toggle('depressed', this.eStop);

    // 5. Nút START và HOLD
    const btnStart = document.getElementById('pal-yp-btn-start');
    if (btnStart) btnStart.classList.toggle('lit', this.startLit);

    const btnHold = document.getElementById('pal-yp-btn-hold');
    if (btnHold) btnHold.classList.toggle('lit', this.holdLit);

    // 6. Icon thanh trạng thái
    const txtMode = document.getElementById('pal-yp-txt-mode');
    if (txtMode) txtMode.textContent = (this.robotMode === 0 ? 'TEACH' : this.robotMode === 1 ? 'PLAY' : 'REMOTE');

    const txtCoord = document.getElementById('pal-yp-txt-coord');
    const icoCoord = document.getElementById('pal-yp-ico-coord');
    if (txtCoord) {
      const meta = COORD_META[this.currentCoord] || COORD_META.JOINT;
      txtCoord.textContent = meta.short;
      txtCoord.style.color = meta.color;
      if (icoCoord) {
        const sym = icoCoord.querySelector('.ico-symbol');
        if (sym) sym.textContent = meta.symbol;
      }
    }

    const symSpeed = document.getElementById('pal-yp-sym-speed');
    const txtSpeed = document.getElementById('pal-yp-txt-speed');
    const pillSpeed = document.getElementById('pal-yp-cur-speed-pill');
    if (symSpeed && txtSpeed) {
      symSpeed.textContent = (this.jogSpeedMode === 'INCH' ? '🐢' : this.jogSpeedMode === 'LOW' ? '⚡' : this.jogSpeedMode === 'MED' ? '⚡⚡' : '⚡⚡⚡');
      txtSpeed.textContent = this.jogSpeedMode;
    }
    if (pillSpeed) pillSpeed.textContent = this.jogSpeeds[this.jogSpeedMode].label;

    const symState = document.getElementById('pal-yp-sym-state');
    const txtState = document.getElementById('pal-yp-txt-state');
    if (symState && txtState) {
      symState.textContent = this.isRunningJob ? '▶' : this.isPaused ? '⏸' : '⏹';
      txtState.textContent = this.isRunningJob ? 'RUN' : this.isPaused ? 'HOLD' : 'STOP';
    }
  }

  updateLiveReadouts(activeAxis = null) {
    if (!this.robot) return;
    this.updateCoordGizmo(activeAxis);
    const a = this.robot.angles;
    const tcp = this.robot.getCurrentTCPWorld();
    const yaw = a.j1 + a.j6;

    // Cập nhật tab ROBOT nếu đang mở
    const elJ1 = document.getElementById('pal-yp-deg-j1');
    if (elJ1) {
      elJ1.textContent = `${a.j1.toFixed(2)}°`;
      document.getElementById('pal-yp-deg-j2').textContent = `${a.j2.toFixed(2)}°`;
      document.getElementById('pal-yp-deg-j3').textContent = `${a.j3.toFixed(2)}°`;
      document.getElementById('pal-yp-deg-j4').textContent = `${a.j4.toFixed(2)}°`;
      document.getElementById('pal-yp-deg-j5').textContent = `${a.j5.toFixed(2)}°`;
      document.getElementById('pal-yp-deg-j6').textContent = `${a.j6.toFixed(2)}°`;

      document.getElementById('pal-yp-val-tcpx').textContent = `${tcp.x.toFixed(4)} m`;
      document.getElementById('pal-yp-val-tcpy').textContent = `${tcp.y.toFixed(4)} m`;
      document.getElementById('pal-yp-val-tcpz').textContent = `${tcp.z.toFixed(4)} m`;
      document.getElementById('pal-yp-val-tcpyaw').textContent = `${yaw.toFixed(2)}°`;
    }

    // Đồng bộ ngược lại các thanh trượt trên Card SCADA Palletizer
    const slJ1 = document.getElementById('slider-pal-j1');
    if (slJ1) slJ1.value = a.j1;
    const slJ2 = document.getElementById('slider-pal-j2');
    if (slJ2) slJ2.value = a.j2;
    const slJ3 = document.getElementById('slider-pal-j3');
    if (slJ3) slJ3.value = a.j3;
    const slJ4 = document.getElementById('slider-pal-j4');
    if (slJ4) slJ4.value = a.j4;
    const slJ5 = document.getElementById('slider-pal-j5');
    if (slJ5) slJ5.value = a.j5;
    const slJ6 = document.getElementById('slider-pal-j6');
    if (slJ6) slJ6.value = a.j6;

    const valJ1 = document.getElementById('val-palletizer-j1');
    if (valJ1) valJ1.textContent = `${a.j1.toFixed(1)}°`;
    const valJ2 = document.getElementById('val-palletizer-j2');
    if (valJ2) valJ2.textContent = `${a.j2.toFixed(1)}°`;
    const valJ3 = document.getElementById('val-palletizer-j3');
    if (valJ3) valJ3.textContent = `${a.j3.toFixed(1)}°`;
    const valJ4 = document.getElementById('val-palletizer-j4');
    if (valJ4) valJ4.textContent = `${a.j4.toFixed(1)}°`;
    const valJ5 = document.getElementById('val-palletizer-j5');
    if (valJ5) valJ5.textContent = `${a.j5.toFixed(1)}°`;
    const valJ6 = document.getElementById('val-palletizer-j6');
    if (valJ6) valJ6.textContent = `${a.j6.toFixed(1)}°`;

    const cardTcpX = document.getElementById('pal-card-tcp-x');
    if (cardTcpX) cardTcpX.textContent = tcp.x.toFixed(3);
    const cardTcpY = document.getElementById('pal-card-tcp-y');
    if (cardTcpY) cardTcpY.textContent = tcp.y.toFixed(3);
    const cardTcpZ = document.getElementById('pal-card-tcp-z');
    if (cardTcpZ) cardTcpZ.textContent = tcp.z.toFixed(3);
    const cardTcpYaw = document.getElementById('pal-card-tcp-yaw');
    if (cardTcpYaw) cardTcpYaw.textContent = yaw.toFixed(1);
  }

  setHumanMessage(text, type = "info") {
    this.systemMessage = text;
    this.systemMessageType = type;
    const pLine = document.getElementById('pal-yp-prompt-line');
    const pPrefix = document.getElementById('pal-yp-prompt-prefix');
    const pText = document.getElementById('pal-yp-prompt-text');
    if (pLine && pPrefix && pText) {
      pLine.className = `yp-prompt-line type-${type}`;
      pPrefix.textContent = (type === 'danger' ? '[LỖI/DỪNG]' : type === 'warning' ? '[CẢNH BÁO]' : type === 'success' ? '[THÀNH CÔNG]' : '[INFO]');
      pText.textContent = text;
    }
  }

  escapeHtml(str) {
    return str.replace(/&/g, '&amp;').replace(/</g, '&lt;').replace(/>/g, '&gt;');
  }

  startLiveUpdateLoop() {
    if (this.liveInterval) clearInterval(this.liveInterval);
    this.liveInterval = setInterval(() => {
      this.updateLiveReadouts();
    }, 100);
  }
}
