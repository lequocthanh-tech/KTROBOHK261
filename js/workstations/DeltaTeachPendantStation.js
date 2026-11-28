import * as THREE from 'three';
import { Delta3DOFKinematics } from '../kinematics/Delta3DOFKinematics.js';
import {
  DELTA_COORD_MODES,
  COORD_META,
  USER_FRAME_PRESETS,
  computeDeltaJogTarget,
  getDeltaFrameBasis,
  ActiveCoordFrameGizmo
} from '../kinematics/CoordinateFrameEngine.js?v=1.1';

/**
 * DeltaTeachPendantStation.js
 * 
 * Industrial Virtual Teach Pendant & Auto Cycle Controller for 3-DOF Parallel Delta Robot
 * Benchmark Specifications:
 * - Upper Fixed Base Radius: R_base = 180 mm
 * - Upper Arm Length: L1 = 200 mm
 * - Lower Arm Length: L2 = 500 mm
 * - Mobile Platform Radius: r_platform = 50 mm
 * - Workspace: Z in [-600, -350] mm, R_max = 250 mm
 * - Cartesian Jog: [X+][X-], [Y+][Y-], [Z+][Z-] with Step (1mm, 10mm, 50mm)
 * - Vacuum Gripper Control: [VACUUM ON/OFF]
 * - Point Memory: Pick (Conveyor), Place (Tray), Safe/Home (High clearance)
 * - Auto Cycle: Gate trajectory (Inverted-U / Pi-curve) with CPM Speed Control
 */
export class DeltaTeachPendantStation {
  constructor(app, options = {}) {
    this.app = app;
    this.deltaRobot = app.deltaRobot;
    this.kinematics = new Delta3DOFKinematics({
      R_base: 180.0,
      r_platform: 50.0,
      L1: 200.0,
      L2: 500.0,
      zMin: -445.0, // Chặn mềm: không để đầu hút chạm sâu cơ khí vào mặt băng tải (-445.5 mm)
      zMax: -340.0,
      rMax: 250.0
    });

    // Window Display & Docking State: 'docked' or 'floating'
    this.dockMode = options.dockMode || 'docked';
    this.isMinimized = false;
    this.windowPos = { x: null, y: null };
    this.isDragging = false;
    this.dragOffset = { x: 0, y: 0 };

    // Cartesian Coordinates (in millimeters, local Delta frame)
    // Z is negative downward from base plate
    this.currentPos = {
      x: 0.0,
      y: 0.0,
      z: -380.0
    };

    // Motor joint angles in degrees
    this.currentAngles = {
      theta1: 1.24,
      theta2: 1.24,
      theta3: 1.24
    };

    // Coordinate System: 'BASE', 'JOINT', 'WORLD', 'TOOL', 'USER'
    this.currentCoord = 'BASE';
    this.currentYaw = 0.0;
    this.jogStep = 10.0;      // mm for BASE/WORLD/TOOL/USER
    this.jogAngleStep = 2.0;  // deg for JOINT & Yaw
    this.showCoordGizmo = true;
    this.showCoordSelector = true;
    this.userFrame = { yaw: 30, pitch: 0, roll: 0, preset: 'ROT30' };
    this.activeJogInterval = null;
    this.coordGizmo = (this.app && this.app.scene)
      ? new ActiveCoordFrameGizmo(this.app.scene, { length: 0.22, labelPrefix: 'DELTA' })
      : null;

    // Vacuum Pneumatic Gripper State
    this.vacuumActive = false;
    this.vacuumPressureKPa = 0.0; // 0 (vent) to -85 (suction)

    // Point Memory Management (Pick, Place, Safe)
    this.selectedPointKey = 'PICK';
    this.pointMemory = {
      PICK: {
        id: 'PICK',
        name: 'Vị trí hút phôi trên băng tải (Pick Belt)',
        x: 0.0,
        y: -120.0,
        z: -404.0,
        desc: 'Hạ sát bề mặt phôi sô-cô-la trên băng tải (không va chạm mặt băng)'
      },
      PLACE: {
        id: 'PLACE',
        name: 'Vị trí thả phôi vào khay chứa (Place Tray)',
        x: 120.0,
        y: 100.0,
        z: -404.0,
        desc: 'Hạ thả êm ái vào ô khay thành phẩm bên cạnh'
      },
      SAFE: {
        id: 'SAFE',
        name: 'Vị trí chờ trên cao an toàn (Safe / Home)',
        x: 0.0,
        y: 0.0,
        z: -355.0,
        desc: 'Độ cao an toàn phía trên mặt băng tải và thanh chia làn'
      }
    };

    // Auto Cycle & Trajectory Execution State
    this.isAutoRunning = false;
    this.isSingleCycle = false;
    this.cycleAborted = false;
    this.cpm = 60; // Cycles Per Minute (20 to 120 CPM)
    this.cycleCount = 0;
    this.activeStage = 'IDLE'; // '1_LIFT', '2_FLY_PICK', '3_LOWER_PICK', '4_GRIP', '5_LIFT_CARRY', '6_FLY_PLACE', '7_LOWER_PLACE', '8_RELEASE', '9_RETURN'
    this.cycleTimeMs = 0;

    // FANUC R-30iB TP Program Editor, Interpreter & Position Registers P[1..12]
    this.activeTpTab = 'PROGRAM'; // 'PROGRAM' | 'JOBS' | 'POSITIONS' | 'PI_AUTO'
    this.isTpRawEdit = false;
    this.isTpLcdExpanded = false;
    this.isTpRunning = false;
    this.isTpLooping = false;
    this.tpAborted = false;
    this.tpCursorLine = 0;
    this.autoLiveLine = -1;
    this.autoLiveLabel = '';
    this.tpRegisters = { 1: 0, 2: 0, 3: 0, 4: 0 };
    this.vr1 = { valid: false, isNG: false, x_mm: 0, z_mm: 0, yawDeg: 0, basePulse: 0, scanX0: 2.8, mesh: null };
    this.trackingActive = false;
    this._telemetryTimer = null;
    this.selectedPosRegId = 1;
    this.positionRegisters = [
      { id: 1, comment: 'HOME',        x:   0.0, y:    0.0, z: -355.0, w:  0.0 },
      { id: 2, comment: 'PICK_APP',    x:   0.0, y: -120.0, z: -355.0, w:  0.0 },
      { id: 3, comment: 'PICK_BELT1',  x:   0.0, y: -120.0, z: -404.0, w:  0.0 },
      { id: 4, comment: 'PLACE_APP',   x:   0.0, y:  190.0, z: -355.0, w:  0.0 },
      { id: 5, comment: 'PLACE_BELT2', x:   0.0, y:  190.0, z: -404.0, w:  0.0 },
      { id: 6, comment: 'SQUARE_A',    x: -95.0, y:  -95.0, z: -380.0, w:  0.0 },
      { id: 7, comment: 'SQUARE_B',    x:  95.0, y:  -95.0, z: -380.0, w: 45.0 },
      { id: 8, comment: 'SQUARE_C',    x:  95.0, y:   95.0, z: -380.0, w: 90.0 },
      { id: 9, comment: 'SQUARE_D',    x: -95.0, y:   95.0, z: -380.0, w:  0.0 },
      { id: 10, comment: 'USER_1',     x:   0.0, y:    0.0, z: -380.0, w:  0.0 },
      { id: 11, comment: 'USER_2',     x:   0.0, y:    0.0, z: -380.0, w:  0.0 },
      { id: 12, comment: 'USER_3',     x:   0.0, y:    0.0, z: -380.0, w:  0.0 }
    ];
    this.currentTpName = 'DELTA_AUTO_VISION';
    this.tpPrograms = {
      'DELTA_AUTO_VISION': {
        name: 'DELTA_AUTO_VISION',
        desc: 'Chương trình chuẩn FANUC M-1iA iRVision + Line Tracking (LNTK[1]): Camera Cognex chụp VR[1] (X,Z,θ), lọc OK/NG, khóa Encoder bám băng tải 1 tốc độ cao & gom cụm 4 thanh Băng 2',
        lines: [
          '! FANUC M-1iA/0.5S - iRVision + Line Tracking (LNTK[1])',
          'UFRAME_NUM=1 ; UTOOL_NUM=1',
          'R[1]=0 ; ! Bo dem cum 4 thanh Bang 2 (Slot 0..3)',
          'LBL[1]',
          'WAIT DI[10]=ON ; ! Cho Camera Cognex quet keo tren Bang 1',
          "VISION RUN_FIND 'COGNEX_CHOCO' ; ! Chup anh & loc OK/NG",
          "VISION GET_OFFSET 'COGNEX_CHOCO' VR[1] JMP,LBL[99]",
          'TRACKING START LNTK[1] ; ! Chot Encoder: X(t)=X0-dP*0.1mm',
          'L P[2:PICK_APP] 2000mm/sec CNT50 VOFFSET,VR[1]',
          'L P[3:PICK_BELT1] 1500mm/sec FINE VOFFSET,VR[1] ; ! Bam dong',
          'RO[1]=ON ; ! Bat giac hut chan khong (-85 kPa)',
          'WAIT 0.06(sec)',
          'TRACKING END LNTK[1] ; ! Nhac len & nan goc Yaw -> 0 deg',
          'L P[4:PLACE_APP] 2000mm/sec CNT50',
          'L P[5:PLACE_BELT2] 1500mm/sec FINE Offset,PR[R[1]]',
          'RO[1]=OFF ; ! Nha keo vao khe cum 4 thanh Bang 2',
          'WAIT 0.06(sec)',
          'R[1]=R[1]+1',
          'IF R[1]>=4,R[1]=0',
          'L P[1:HOME] 2000mm/sec CNT50',
          'JMP LBL[1]',
          'LBL[99] ; ! Keo loi NG -> Xilanh DO_REJECT gat loai',
          'JMP LBL[1]',
          'END'
        ]
      },
      'DELTA_PICK_PLACE': {
        name: 'DELTA_PICK_PLACE',
        desc: 'Gắp thả 4 chu kỳ dùng bộ đếm thanh ghi R[1] & tọa độ P[1..5] người dùng cài đặt',
        lines: [
          '! CHU TRINH GAP THA CO BAN (4 THANH / CUM)',
          'R[1]=0',
          'LBL[1]',
          'J P[1:HOME] 80% FINE',
          'L P[2:PICK_APP] 1500mm/sec CNT50',
          'L P[3:PICK_BELT1] 800mm/sec FINE',
          'RO[1]=ON',
          'WAIT 0.15(sec)',
          'L P[2:PICK_APP] 1500mm/sec CNT50',
          'L P[4:PLACE_APP] 1800mm/sec CNT50',
          'L P[5:PLACE_BELT2] 800mm/sec FINE',
          'RO[1]=OFF',
          'WAIT 0.15(sec)',
          'R[1]=R[1]+1',
          'IF R[1]<4,JMP LBL[1]',
          'J P[1:HOME] 80% FINE',
          'END'
        ]
      },
      'DELTA_SQUARE_DEMO': {
        name: 'DELTA_SQUARE_DEMO',
        desc: 'Di chuyển quỹ đạo hình vuông kết hợp xoay trục Yaw (P[6]..P[9]) để kiểm tra nội suy',
        lines: [
          '! QUY DAO HINH VUONG + XOAY YAW 45/90 DO',
          'J P[1:HOME] 80% FINE',
          'L P[6:SQUARE_A] 1000mm/sec FINE',
          'L P[7:SQUARE_B] 1000mm/sec FINE',
          'L P[8:SQUARE_C] 1000mm/sec FINE',
          'L P[9:SQUARE_D] 1000mm/sec FINE',
          'L P[6:SQUARE_A] 1000mm/sec FINE',
          'J P[1:HOME] 80% FINE',
          'END'
        ]
      }
    };

    // Prompt message
    this.systemMessage = "Sẵn sàng vận hành Robot Delta 4-DOF. Soạn/chạy code FANUC TP ở khung trên, hoặc Jog & dạy điểm P[1..12].";
    this.systemMessageType = "info";

    this.container = null;
    this.floatingHost = null;

    this.storageKey = 'dt_delta_pendant_v2';
    this._defaultTpProgramsSnapshot = JSON.parse(JSON.stringify(this.tpPrograms));
    this._defaultPosRegistersSnapshot = JSON.parse(JSON.stringify(this.positionRegisters));
    this.loadFromLocalStorage();
    this.syncRegistersToPointMemory();

    // Initialize initial kinematics pose
    this.updateKinematicsPose(this.currentPos.x, this.currentPos.y, this.currentPos.z);
  }

  /**
   * Updates coordinates, solves IK, and commands the 3D model
   */
  updateKinematicsPose(x, y, z, yawDeg = this.currentYaw) {
    this.currentPos.x = Number(x.toFixed(2));
    this.currentPos.y = Number(y.toFixed(2));
    this.currentPos.z = Number(z.toFixed(2));
    this.currentYaw = Number((yawDeg || 0).toFixed(2));

    const ik = this.kinematics.inverseKinematics(this.currentPos.x, this.currentPos.y, this.currentPos.z);
    if (ik.success) {
      this.currentAngles = ik.thetaDeg;
      if (this.deltaRobot && this.deltaRobot.setDeltaCartesian) {
        this.deltaRobot.setDeltaCartesian(
          this.currentPos.x,
          this.currentPos.y,
          this.currentPos.z,
          this.currentYaw
        );
      } else if (this.deltaRobot && this.deltaRobot.setJointAngles) {
        this.deltaRobot.setJointAngles(
          this.currentAngles.theta1,
          this.currentAngles.theta2,
          this.currentAngles.theta3,
          this.currentYaw
        );
      }
      this.app?.updateDeltaUIFromModel?.();
      this.updateCoordGizmo();
      this.app?.syncSingularityUI?.('delta');
      this.app?.markSceneDirty?.();
    }

    return ik;
  }

  /**
   * Initializes DOM and mounts UI
   */
  initDOM(containerEl = null) {
    if (containerEl) {
      this.container = containerEl;
      this.dockMode = 'docked';
    }

    // Ensure floating host container exists in DOM
    let host = document.getElementById('delta-pendant-floating');
    if (!host) {
      host = document.createElement('div');
      host.id = 'delta-pendant-floating';
      host.className = 'delta-pendant-floating';
      host.style.display = 'none';
      document.body.appendChild(host);
    }
    this.floatingHost = host;

    // Singleton guard: remove any duplicate #delta-teach-pendant nodes so IDs never collide
    const existingNodes = document.querySelectorAll('#delta-teach-pendant');
    if (existingNodes.length > 1) {
      existingNodes.forEach((node, idx) => {
        if (idx > 0) node.remove();
      });
    }

    if (!document.getElementById('delta-teach-pendant')) {
      this.renderPendantHTML();
      this.bindEvents();
    }

    this.applyDockMode(false);
    this.updateCoordUI();
    this.syncCoordToggleUI();
    this.renderTpAllViews();
    this.updateLiveDisplay();
    this.syncCollisionStrip();
    if (!this._telemetryTimer) {
      this._telemetryTimer = setInterval(() => {
        if (this.isPendantVisible()) {
          this.updateVisionTrackingTelemetry();
        }
      }, 160);
    }
  }

  setDockMode(mode, autoShow = false) {
    this.dockMode = mode;
    this.applyDockMode(autoShow);
  }

  applyDockMode(autoShow = false) {
    const pendantEl = document.getElementById('delta-teach-pendant');
    if (!pendantEl) return;

    if (this.dockMode === 'docked' && this.container) {
      this.floatingHost.style.display = 'none';
      pendantEl.classList.add('is-docked');
      pendantEl.classList.remove('is-floating');
      this.container.appendChild(pendantEl);
      this.updateCoordGizmo();
    } else {
      pendantEl.classList.remove('is-docked');
      pendantEl.classList.add('is-floating');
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

    const btnDock = document.getElementById('dp-btn-toggle-dock');
    if (btnDock) {
      btnDock.innerHTML = (this.dockMode === 'docked') 
        ? '<span>🪟 Thả nổi (Float)</span>' 
        : '<span>📌 Ghim phải (Dock)</span>';
    }
  }

  toggleFloating() {
    if (this.dockMode === 'floating') {
      const isVisible = (this.floatingHost && this.floatingHost.style.display !== 'none');
      if (isVisible) {
        this.hide();
      } else {
        this.show();
      }
    } else {
      if (this.app && this.app.activeWorkstation === 'delta') {
        this.app.switchWorkstation('default');
      }
      this.setDockMode('floating', true);
      this.show();
    }
  }

  show() {
    if (this.dockMode === 'floating' && this.floatingHost) {
      // Chỉ hiển thị 1 tay cầm nổi tại 1 thời điểm: ẩn các tay cầm khác để không chồng lấp
      const otherArm = document.getElementById('yaskawa-pendant-floating');
      if (otherArm) otherArm.style.display = 'none';
      const otherPal = document.getElementById('palletizer-pendant-floating');
      if (otherPal) otherPal.style.display = 'none';
      this.floatingHost.style.display = 'block';
      this.updateLiveDisplay();
      this.updateCoordGizmo();
    } else if (this.dockMode === 'docked') {
      this.updateCoordGizmo();
    }
  }

  showFloating() {
    if (this.dockMode !== 'floating') {
      if (this.app && this.app.activeWorkstation === 'delta') {
        this.app.switchWorkstation('default');
      }
      this.setDockMode('floating', true);
    }
    this.show();
  }

  toggleFloatWindow() {
    this.toggleFloating();
  }

  hide() {
    if (this.floatingHost) {
      this.floatingHost.style.display = 'none';
    }
    if (this.dockMode === 'docked') {
      this.setDockMode('floating', false);
      if (this.app && this.app.activeWorkstation === 'delta') {
        this.app.switchWorkstation('default');
      }
    }
    if (this.coordGizmo) {
      this.coordGizmo.setVisible(false);
      this.app?.markSceneDirty?.();
    }
  }

  /**
   * Renders the master HTML structure
   */
  renderPendantHTML() {
    const html = `
      <div id="delta-teach-pendant" class="delta-teach-pendant ${this.dockMode === 'docked' ? 'is-docked' : 'is-floating'}">
        
        <!-- Header Bar -->
        <div class="dp-header-handle" id="dp-drag-handle">
          <div class="dp-header-title">
            <span class="dp-brand-logo">DELTA 4-DOF</span>
            <span class="dp-model-badge">PARALLEL PICKER // TEACH PENDANT</span>
            <span class="dp-status-pill" id="dp-header-status-pill">STANDBY</span>
          </div>
          <div class="dp-header-actions">
            <button class="dp-win-btn" id="dp-btn-toggle-dock" title="Ghim sang phải / Thả nổi">
              ${this.dockMode === 'docked' ? '🪟 Thả nổi' : '📌 Ghim'}
            </button>
            <button class="dp-win-btn" id="dp-btn-minimize" title="Thu nhỏ / Mở rộng">➖</button>
            <button class="dp-win-btn dp-win-close" id="dp-btn-close" title="Ẩn tay cầm">✕</button>
          </div>
        </div>

        <!-- Scrollable Pendant Body -->
        <div class="dp-pendant-body" id="dp-pendant-body">

          <!-- 1. Geometric Specs Banner -->
          <div class="dp-specs-banner">
            <div class="dp-spec-chip"><span>R_base:</span> <b>180 mm</b></div>
            <div class="dp-spec-chip"><span>L1 (Biceps):</span> <b>200 mm</b></div>
            <div class="dp-spec-chip"><span>L2 (Rods):</span> <b>500 mm</b></div>
            <div class="dp-spec-chip"><span>r_plat:</span> <b>50 mm</b></div>
            <div class="dp-spec-chip highlight"><span>Z Work:</span> <b>[-445, -340] mm</b></div>
            <div class="dp-spec-chip highlight"><span>R_max:</span> <b>250 mm</b></div>
          </div>

          <!-- 1b. FANUC R-30iB TP PROGRAMMING & POSITION REGISTER LCD -->
          <div class="dp-card dp-tp-lcd ${this.isTpLcdExpanded ? 'is-expanded' : ''}" id="dp-tp-lcd-card">
            <div class="dp-card-header">
              <div class="dp-tp-prog-meta">
                <span class="dp-card-title">💻 LẬP TRÌNH FANUC TP (M-1iA/0.5S)</span>
                <span class="dp-tp-prog-name" id="dp-tp-active-name">${this.currentTpName}</span>
                <span class="live-trace-pill" id="dp-tp-live-pill" style="display:none;">● AUTO LIVE</span>
              </div>
              <div class="dp-tp-actions">
                <div class="dp-tp-reg-strip" id="dp-tp-reg-strip" title="Thanh ghi đếm FANUC TP R[1]..R[3]">
                  <span>R[1]=<b id="dp-reg-1">0</b></span>
                  <span>R[2]=<b id="dp-reg-2">0</b></span>
                </div>
                <button type="button" class="dp-action-btn" id="dp-tp-btn-expand" title="Mở rộng / Thu gọn màn hình code FANUC TP">⤢ MỞ RỘNG</button>
              </div>
            </div>

            <!-- 4-Tab Navigation -->
            <div class="dp-tp-tabs" id="dp-tp-tabs">
              <button type="button" class="dp-tp-tab-btn active" data-tptab="PROGRAM">📝 1. CODE FANUC TP</button>
              <button type="button" class="dp-tp-tab-btn" data-tptab="JOBS">📁 2. CHỌN / TẠO JOB</button>
              <button type="button" class="dp-tp-tab-btn" data-tptab="POSITIONS" id="dp-tp-tab-pos-btn">📍 3. TỌA ĐỘ P[1..${this.positionRegisters.length}]</button>
              <button type="button" class="dp-tp-tab-btn" data-tptab="PI_AUTO">⚡ 4. QUỸ ĐẠO Π NHANH</button>
            </div>

            <!-- PANE 1: FANUC TP CODE EDITOR & RUNNER -->
            <div class="dp-tp-pane" id="dp-tp-pane-program" style="display:flex; flex-direction:column; gap:7px;">
              <div class="dp-tp-toolbar">
                <div class="dp-tp-actions">
                  <button type="button" class="dp-action-btn btn-goto" id="dp-tp-btn-run-once" title="Chạy thực tế chương trình FANUC TP 1 lần từ đầu đến END">▶ CHẠY 1 LẦN</button>
                  <button type="button" class="dp-action-btn btn-teach" id="dp-tp-btn-run-loop" title="Chạy lặp liên tục chương trình FANUC TP (hoặc đến khi bấm DỪNG)">🔁 CHẠY LẶP</button>
                  <button type="button" class="dp-action-btn" id="dp-tp-btn-step" title="Chạy từng dòng lệnh đang chọn">⏭ 1 DÒNG</button>
                  <button type="button" class="dp-action-btn" id="dp-tp-btn-stop" style="background:#991b1b; border-color:#ef4444;" title="Dừng chương trình FANUC TP">⏹ DỪNG</button>
                </div>
                <div class="dp-tp-actions">
                  <button type="button" class="dp-action-btn" id="dp-tp-btn-toggle-raw" style="background:#1e3a8a; border-color:#60a5fa;" title="Chuyển sang khung soạn thảo text nhiều dòng để tự viết/dán code FANUC TP">✏️ SỬA CODE TỰ DO</button>
                  <button type="button" class="dp-action-btn" id="dp-tp-btn-del-line" style="background:#3f1d1d; border-color:#7f1d1d;" title="Xóa dòng đang chọn">🗑 XÓA DÒNG</button>
                </div>
              </div>

              <!-- Live iRVision & Conveyor Line Tracking Telemetry -->
              <div class="dp-vision-track-bar" id="dp-vision-track-bar">
                <div class="dp-vt-row">
                  <span class="dp-vt-badge" id="dp-vt-badge">STANDBY</span>
                  <span class="dp-vt-item">VR[1]: X=<b id="dp-vt-vrx">+0.0</b>mm Z=<b id="dp-vt-vrz">+0.0</b>mm θ=<b id="dp-vt-vryaw">0.0°</b></span>
                  <span class="dp-vt-item">FIFO OK=<b id="dp-vt-queue">0</b> | NG=<b id="dp-vt-ng">0</b></span>
                </div>
                <div class="dp-vt-row">
                  <span class="dp-vt-item">LNTK[1] Pulse=<b id="dp-vt-pulse">0</b> | ΔP=<b id="dp-vt-dpulse">0</b> | Belt1=<b id="dp-vt-speed">0</b> mm/s</span>
                  <span class="dp-vt-formula"><code>X(t)=X0−ΔP×0.1mm</code></span>
                </div>
              </div>

              <!-- Quick Insert Chips -->
              <div class="dp-tp-cmd-bar" id="dp-tp-cmd-bar">
                <span style="font-size:10px; color:#94a3b8; font-weight:700;">Chèn nhanh:</span>
                <button type="button" class="dp-tp-cmd-chip" data-cmd="VISION RUN_FIND 'COGNEX_CHOCO'">VISION RUN_FIND</button>
                <button type="button" class="dp-tp-cmd-chip" data-cmd="VISION GET_OFFSET 'COGNEX_CHOCO' VR[1] JMP,LBL[99]">GET_OFFSET VR[1]</button>
                <button type="button" class="dp-tp-cmd-chip" data-cmd="TRACKING START LNTK[1]">TRACKING START</button>
                <button type="button" class="dp-tp-cmd-chip" data-cmd="L P[2:PICK_APP] 2000mm/sec CNT50 VOFFSET,VR[1]">L P[2] VOFFSET</button>
                <button type="button" class="dp-tp-cmd-chip" data-cmd="L P[3:PICK_BELT1] 1500mm/sec FINE VOFFSET,VR[1]">L P[3] VOFFSET</button>
                <button type="button" class="dp-tp-cmd-chip" data-cmd="TRACKING END LNTK[1]">TRACKING END</button>
                <button type="button" class="dp-tp-cmd-chip" data-cmd="L P[5:PLACE_BELT2] 1500mm/sec FINE Offset,PR[R[1]]">L P[5] PR[R[1]]</button>
                <button type="button" class="dp-tp-cmd-chip" data-cmd="RO[1]=ON">RO[1]=ON</button>
                <button type="button" class="dp-tp-cmd-chip" data-cmd="RO[1]=OFF">RO[1]=OFF</button>
                <button type="button" class="dp-tp-cmd-chip" data-cmd="WAIT 0.06(sec)">WAIT 0.06s</button>
                <button type="button" class="dp-tp-cmd-chip" data-cmd="WAIT DI[10]=ON">WAIT DI[10]</button>
                <button type="button" class="dp-tp-cmd-chip" data-cmd="LBL[1]">LBL[1]</button>
                <button type="button" class="dp-tp-cmd-chip" data-cmd="JMP LBL[1]">JMP LBL[1]</button>
                <button type="button" class="dp-tp-cmd-chip" data-cmd="R[1]=R[1]+1">R[1]=R[1]+1</button>
                <button type="button" class="dp-tp-cmd-chip" data-cmd="IF R[1]>=4,R[1]=0">IF R[1]&gt;=4</button>
              </div>

              <!-- Table View (rendered dynamically) -->
              <div id="dp-tp-code-view-host"></div>
            </div>

            <!-- PANE 2: SELECT OR CREATE TP JOB -->
            <div class="dp-tp-pane" id="dp-tp-pane-jobs" style="display:none; flex-direction:column; gap:8px;">
              <div id="dp-tp-jobs-host"></div>
            </div>

            <!-- PANE 3: POSITION REGISTERS P[1..12] -->
            <div class="dp-tp-pane" id="dp-tp-pane-positions" style="display:none; flex-direction:column; gap:8px;">
              <div id="dp-tp-positions-host"></div>
            </div>

            <!-- PANE 4: QUICK PI-CURVE AUTO CYCLE (EXISTING) -->
            <div class="dp-tp-pane" id="dp-tp-pane-piauto" style="display:none; flex-direction:column; gap:8px;">
              <div class="dp-card-header" style="padding:0;">
                <span class="dp-card-title">⚡ QUỸ ĐẠO CHUYỂN ĐỘNG TỰ ĐỘNG (GATE TRAJECTORY / Π-CURVE)</span>
                <span class="dp-cycle-counter-badge">ĐÃ GẮP THẢ: <b id="dp-disp-cycle-count">0</b> CHU KỲ</span>
              </div>

              <div class="dp-trajectory-stages-strip">
                <div class="dp-stage-step" id="dp-stg-1">1. Nhấc Z_safe</div>
                <div class="dp-stage-arrow">➔</div>
                <div class="dp-stage-step" id="dp-stg-2">2. Lao tới Pick</div>
                <div class="dp-stage-arrow">➔</div>
                <div class="dp-stage-step" id="dp-stg-3">3. Hạ & Hút phôi</div>
                <div class="dp-stage-arrow">➔</div>
                <div class="dp-stage-step" id="dp-stg-4">4. Nhấc Z_safe</div>
                <div class="dp-stage-arrow">➔</div>
                <div class="dp-stage-step" id="dp-stg-5">5. Lao tới Khay</div>
                <div class="dp-stage-arrow">➔</div>
                <div class="dp-stage-step" id="dp-stg-6">6. Hạ & Nhả khay</div>
                <div class="dp-stage-arrow">➔</div>
                <div class="dp-stage-step" id="dp-stg-7">7. Về Safe</div>
              </div>

              <div class="dp-cpm-control-row">
                <div class="dp-cpm-label-wrap">
                  <span class="dp-cpm-title">TỐC ĐỘ CHU KỲ (CPM):</span>
                  <b class="dp-cpm-val" id="dp-disp-cpm">${this.cpm} CPM</b>
                  <span class="dp-cpm-period" id="dp-disp-period">(${(60 / this.cpm).toFixed(2)} giây/chu kỳ)</span>
                </div>
                <div class="dp-slider-wrap">
                  <span style="font-size: 11px; color: #94a3b8;">20</span>
                  <input type="range" min="20" max="120" step="5" value="${this.cpm}" class="dp-cpm-slider" id="dp-slider-cpm">
                  <span style="font-size: 11px; color: #38bdf8; font-weight: 800;">120</span>
                </div>
              </div>

              <div class="dp-cycle-buttons-row">
                <button class="dp-master-btn btn-auto-run" id="dp-btn-auto-run">
                  <span class="dp-btn-icon">▶</span>
                  <span>AUTO RUN (Π)</span>
                </button>
                <button class="dp-master-btn btn-single-cycle" id="dp-btn-single-cycle">
                  <span class="dp-btn-icon">⚡</span>
                  <span>1 CHU KỲ</span>
                </button>
                <button class="dp-master-btn btn-stop" id="dp-btn-stop-cycle">
                  <span class="dp-btn-icon">⏹</span>
                  <span>DỪNG (STOP)</span>
                </button>
                <button class="dp-master-btn btn-reset" id="dp-btn-reset-tray">
                  <span class="dp-btn-icon">🔄</span>
                  <span>RESET KHAY</span>
                </button>
                <button class="dp-master-btn" id="dp-btn-matlab-plot" style="background:#1e3a8a; border-color:#60a5fa; color:#93c5fd;" title="Xem Đồ Thị Động Học MATLAB (Theta, Vận Tốc, Gia Tốc)">
                  <span class="dp-btn-icon">📈</span>
                  <span>ĐỒ THỊ MATLAB</span>
                </button>
              </div>
            </div>
          </div>

          <!-- 2. Multi-Coordinate System Jog Control & Live Readouts -->
          <div class="dp-card">
            <div class="dp-card-header">
              <span class="dp-card-title">🕹️ JOG ĐA HỆ TỌA ĐỘ (NHẤN & GIỮ ĐỂ DI CHUYỂN)</span>
              <div class="dp-step-selector" id="dp-step-selector">
                <button type="button" class="dp-step-btn btn-coord-collapse" id="dp-btn-toggle-coord-panel" title="Ẩn/Hiện thanh chọn các hệ tọa độ tùy chỉnh (BASE, JOINT, WORLD, TOOL, USER)">👁️ Ẩn Tọa Độ</button>
                <span class="dp-step-label" id="dp-step-label">BƯỚC (STEP):</span>
                <button class="dp-step-btn" data-step="1" data-deg="0.5" id="dp-step-0">1 mm</button>
                <button class="dp-step-btn active" data-step="10" data-deg="2" id="dp-step-1">10 mm</button>
                <button class="dp-step-btn" data-step="50" data-deg="5" id="dp-step-2">50 mm</button>
              </div>
            </div>

            <!-- Collapsible Custom Coordinate System Panel -->
            <div class="coord-custom-panel" id="dp-coord-custom-panel" style="display: ${this.showCoordSelector ? 'flex' : 'none'};">
              <!-- Coordinate System Selector Pills + 3D Gizmo Toggle -->
              <div class="coord-pill-bar" id="dp-coord-pill-bar">
                ${DELTA_COORD_MODES.map(m => `
                  <button type="button" class="coord-pill-btn ${this.currentCoord === m ? 'active' : ''}" data-coord="${m}" title="${COORD_META[m].desc}">
                    ${COORD_META[m].icon} ${m}
                  </button>
                `).join('')}
                <button type="button" class="coord-gizmo-toggle ${this.showCoordGizmo ? 'active' : ''}" id="dp-btn-toggle-gizmo" title="Bật/Tắt hiển thị hệ trục tọa độ 3D tại đầu hút Delta">
                  ${this.showCoordGizmo ? '🧭 Trục 3D: BẬT' : '🚫 Trục 3D: ẨN'}
                </button>
              </div>

              <div class="coord-info-bar" id="dp-coord-info-bar">
                ${COORD_META[this.currentCoord].desc}
              </div>

              <!-- User Frame UF#1 Custom Orientation Bar (Visible when USER selected) -->
              <div class="user-frame-bar" id="dp-user-frame-bar" style="display: ${this.currentCoord === 'USER' ? 'flex' : 'none'};">
                <span class="uf-title">UF#1:</span>
                <label>Yaw° <input type="number" class="uf-input" id="dp-uf-yaw" value="${this.userFrame.yaw}" step="5"></label>
                <label>Pitch° <input type="number" class="uf-input" id="dp-uf-pitch" value="${this.userFrame.pitch}" step="5"></label>
                <label>Roll° <input type="number" class="uf-input" id="dp-uf-roll" value="${this.userFrame.roll}" step="5"></label>
                <div class="uf-presets">
                  ${Object.entries(USER_FRAME_PRESETS).map(([k, p]) => `
                    <button type="button" class="uf-preset-btn ${this.userFrame.preset === k ? 'active' : ''}" data-preset="${k}" title="${p.label}">${k === 'ZERO' ? '0°' : k === 'ROT30' ? '30°' : k === 'ROT45' ? '45°' : 'N15°'}</button>
                  `).join('')}
                </div>
              </div>
            </div>

            <!-- Industrial Collision Guard Strip (FSU / SHOCK LOCK) -->
            <div class="collision-guard-strip" id="dp-col-strip">
              <span class="col-status-badge col-badge-ok" id="dp-col-badge">🛡️ FSU GUARD: OK</span>
              <div class="col-strip-actions">
                <button type="button" class="col-mode-btn" id="dp-btn-col-mode" title="Đổi chế độ bảo vệ: FSU_GUARD ↔ SHOCK_LOCK">🛡️ FSU</button>
                <button type="button" class="col-reset-btn" id="dp-btn-col-reset" title="Reset khóa va chạm Robot Delta">🔄 RESET</button>
                <button type="button" class="col-zones-btn" id="dp-btn-col-zones" title="Bật/Tắt khung vùng an toàn 3D">👁️ Vùng 3D</button>
              </div>
            </div>

            <!-- 4-Axis Jog Keys Grid -->
            <div class="dp-jog-axes-grid" id="dp-jog-axes-grid">
              
              <!-- Axis 0 -->
              <div class="dp-jog-axis-box axis-x" id="dp-axis-box-0">
                <div class="dp-axis-name" id="dp-axis-name-0">TRỤC Xb (NGANG)</div>
                <div class="dp-jog-controls-row">
                  <button class="dp-jog-btn btn-neg" data-axis-idx="0" data-dir="-1" id="dp-jog-0-neg">[X -]</button>
                  <div class="dp-axis-val-display" id="dp-disp-ax0">${this.currentPos.x.toFixed(1)} <small>mm</small></div>
                  <button class="dp-jog-btn btn-pos" data-axis-idx="0" data-dir="1" id="dp-jog-0-pos">[X +]</button>
                </div>
              </div>

              <!-- Axis 1 -->
              <div class="dp-jog-axis-box axis-y" id="dp-axis-box-1">
                <div class="dp-axis-name" id="dp-axis-name-1">TRỤC Yb (DỌC)</div>
                <div class="dp-jog-controls-row">
                  <button class="dp-jog-btn btn-neg" data-axis-idx="1" data-dir="-1" id="dp-jog-1-neg">[Y -]</button>
                  <div class="dp-axis-val-display" id="dp-disp-ax1">${this.currentPos.y.toFixed(1)} <small>mm</small></div>
                  <button class="dp-jog-btn btn-pos" data-axis-idx="1" data-dir="1" id="dp-jog-1-pos">[Y +]</button>
                </div>
              </div>

              <!-- Axis 2 -->
              <div class="dp-jog-axis-box axis-z" id="dp-axis-box-2">
                <div class="dp-axis-name" id="dp-axis-name-2">TRỤC Zb (CAO)</div>
                <div class="dp-jog-controls-row">
                  <button class="dp-jog-btn btn-neg" data-axis-idx="2" data-dir="-1" id="dp-jog-2-neg" title="Hạ thấp xuống">[Z -]</button>
                  <div class="dp-axis-val-display" id="dp-disp-ax2">${this.currentPos.z.toFixed(1)} <small>mm</small></div>
                  <button class="dp-jog-btn btn-pos" data-axis-idx="2" data-dir="1" id="dp-jog-2-pos" title="Nâng lên cao">[Z +]</button>
                </div>
              </div>

              <!-- Axis 3 (4th-Axis Yaw / Tool Rotation) -->
              <div class="dp-jog-axis-box axis-w" id="dp-axis-box-3">
                <div class="dp-axis-name" id="dp-axis-name-3">XOAY YAW (θ4)</div>
                <div class="dp-jog-controls-row">
                  <button class="dp-jog-btn btn-neg" data-axis-idx="3" data-dir="-1" id="dp-jog-3-neg">[Yaw -]</button>
                  <div class="dp-axis-val-display" id="dp-disp-ax3">${this.currentYaw.toFixed(1)} <small>°</small></div>
                  <button class="dp-jog-btn btn-pos" data-axis-idx="3" data-dir="1" id="dp-jog-3-pos">[Yaw +]</button>
                </div>
              </div>

            </div>

            <!-- Kinematics Readout & Workspace Status -->
            <div class="dp-kinematics-readout-row">
              <div class="dp-k-box">
                <span class="dp-k-label">BÁN KÍNH R:</span>
                <b class="dp-k-val" id="dp-disp-r">0.0 mm</b>
                <span class="dp-k-sub">(Max 250 mm)</span>
              </div>
              <div class="dp-k-box">
                <span class="dp-k-label">THETA 1:</span>
                <b class="dp-k-val" id="dp-disp-th1">${this.currentAngles.theta1.toFixed(1)}°</b>
              </div>
              <div class="dp-k-box">
                <span class="dp-k-label">THETA 2:</span>
                <b class="dp-k-val" id="dp-disp-th2">${this.currentAngles.theta2.toFixed(1)}°</b>
              </div>
              <div class="dp-k-box">
                <span class="dp-k-label">THETA 3:</span>
                <b class="dp-k-val" id="dp-disp-th3">${this.currentAngles.theta3.toFixed(1)}°</b>
              </div>
              <div class="dp-k-box">
                <span class="dp-k-label">YAW (θ4):</span>
                <b class="dp-k-val" id="dp-disp-yaw">${this.currentYaw.toFixed(1)}°</b>
              </div>
            </div>

            <div class="dp-workspace-status-badge badge-ok" id="dp-ws-badge">
              <span class="dp-status-dot"></span>
              <span id="dp-ws-badge-text">TRONG VÙNG LÀM VIỆC AN TOÀN (WORKSPACE OK)</span>
            </div>
          </div>

          <!-- 3. Vacuum Gripper Control Card -->
          <div class="dp-card dp-card-vacuum">
            <div class="dp-card-header">
              <span class="dp-card-title">💨 ĐIỀU KHIỂN GIÁC HÚT CHÂN KHÔNG (VACUUM GRIPPER)</span>
              <span class="dp-vacuum-gauge-val" id="dp-disp-vacuum-kpa">0.0 kPa (VENT)</span>
            </div>

            <div class="dp-vacuum-action-row">
              <button class="dp-vacuum-toggle-btn" id="dp-btn-toggle-vacuum">
                <span class="dp-vacuum-led" id="dp-led-vacuum"></span>
                <span class="dp-vacuum-btn-text" id="dp-text-vacuum">BẬT GIÁC HÚT (VACUUM ON)</span>
              </button>
              <div class="dp-vacuum-status-desc">
                <span>Áp suất: <b>-85 kPa</b> khi hút phôi, <b>0 kPa</b> khi nhả khí.</span>
                <span style="color: #94a3b8; font-size: 11px;">Tự động khóa phôi kẹo khi hạ sát điểm Pick.</span>
              </div>
            </div>
          </div>

          <!-- 4. Point Memory Management (Dạy điểm Gắp - Thả - Safe) -->
          <div class="dp-card">
            <div class="dp-card-header">
              <span class="dp-card-title">📍 QUẢN LÝ BỘ NHỚ ĐIỂM (POINT MEMORY TEACHING)</span>
              <div class="dp-point-actions">
                <button class="dp-action-btn btn-teach" id="dp-btn-teach-current">
                  📸 GÁN TỌA ĐỘ HIỆN TẠI VÀO ĐIỂM (TEACH)
                </button>
                <button class="dp-action-btn btn-goto" id="dp-btn-goto-point">
                  ▶ DI CHUYỂN TỚI ĐIỂM NÀY
                </button>
              </div>
            </div>

            <!-- Point Cards Grid -->
            <div class="dp-point-cards-grid">

              <!-- Pick Point -->
              <div class="dp-point-item ${this.selectedPointKey === 'PICK' ? 'active' : ''}" data-key="PICK" id="dp-pt-card-PICK">
                <div class="dp-pt-header">
                  <div class="dp-pt-radio ${this.selectedPointKey === 'PICK' ? 'checked' : ''}"></div>
                  <b class="dp-pt-name">1. ĐIỂM PICK (BĂNG TẢI)</b>
                  <span class="dp-pt-chip chip-pick">HÚT PHÔI</span>
                </div>
                <div class="dp-pt-coords">
                  <span>X: <b id="dp-val-pick-x">${this.pointMemory.PICK.x}</b></span>
                  <span>Y: <b id="dp-val-pick-y">${this.pointMemory.PICK.y}</b></span>
                  <span>Z: <b id="dp-val-pick-z">${this.pointMemory.PICK.z}</b> mm</span>
                </div>
                <div class="dp-pt-desc">${this.pointMemory.PICK.desc}</div>
              </div>

              <!-- Place Point -->
              <div class="dp-point-item ${this.selectedPointKey === 'PLACE' ? 'active' : ''}" data-key="PLACE" id="dp-pt-card-PLACE">
                <div class="dp-pt-header">
                  <div class="dp-pt-radio ${this.selectedPointKey === 'PLACE' ? 'checked' : ''}"></div>
                  <b class="dp-pt-name">2. ĐIỂM PLACE (KHAY CHỨA)</b>
                  <span class="dp-pt-chip chip-place">THẢ VÀO KHAY</span>
                </div>
                <div class="dp-pt-coords">
                  <span>X: <b id="dp-val-place-x">${this.pointMemory.PLACE.x}</b></span>
                  <span>Y: <b id="dp-val-place-y">${this.pointMemory.PLACE.y}</b></span>
                  <span>Z: <b id="dp-val-place-z">${this.pointMemory.PLACE.z}</b> mm</span>
                </div>
                <div class="dp-pt-desc">${this.pointMemory.PLACE.desc}</div>
              </div>

              <!-- Safe / Home Point -->
              <div class="dp-point-item ${this.selectedPointKey === 'SAFE' ? 'active' : ''}" data-key="SAFE" id="dp-pt-card-SAFE">
                <div class="dp-pt-header">
                  <div class="dp-pt-radio ${this.selectedPointKey === 'SAFE' ? 'checked' : ''}"></div>
                  <b class="dp-pt-name">3. ĐIỂM SAFE / HOME</b>
                  <span class="dp-pt-chip chip-safe">CHỜ TRÊN CAO</span>
                </div>
                <div class="dp-pt-coords">
                  <span>X: <b id="dp-val-safe-x">${this.pointMemory.SAFE.x}</b></span>
                  <span>Y: <b id="dp-val-safe-y">${this.pointMemory.SAFE.y}</b></span>
                  <span>Z: <b id="dp-val-safe-z">${this.pointMemory.SAFE.z}</b> mm</span>
                </div>
                <div class="dp-pt-desc">${this.pointMemory.SAFE.desc}</div>
              </div>

            </div>

            <!-- Manual Numeric Entry Modal Trigger / Inline Editor -->
            <div class="dp-manual-edit-row">
              <span style="font-size: 11.5px; color: #94a3b8; font-weight: 700;">Nhập số thủ công cho điểm đang chọn:</span>
              <div class="dp-inputs-wrap">
                <label>X: <input type="number" id="dp-inp-pt-x" value="${this.pointMemory[this.selectedPointKey].x}"></label>
                <label>Y: <input type="number" id="dp-inp-pt-y" value="${this.pointMemory[this.selectedPointKey].y}"></label>
                <label>Z: <input type="number" id="dp-inp-pt-z" value="${this.pointMemory[this.selectedPointKey].z}"></label>
                <button class="dp-action-btn btn-save-inputs" id="dp-btn-save-inputs">💾 LƯU SỐ</button>
              </div>
            </div>

          </div>

          <!-- 5. Prompt & Interlock Message Bar -->
          <div class="dp-prompt-line" id="dp-prompt-line">
            <span class="dp-prompt-prefix" id="dp-prompt-prefix">[INFO]</span>
            <span class="dp-prompt-text" id="dp-prompt-text">${this.systemMessage}</span>
          </div>

        </div>

      </div>
    `;

    document.querySelectorAll('#delta-teach-pendant').forEach(el => el.remove());
    if (this.floatingHost) this.floatingHost.innerHTML = '';

    if (this.dockMode === 'docked' && this.container) {
      this.container.innerHTML = html;
    } else if (this.floatingHost) {
      this.floatingHost.innerHTML = html;
    }
  }

  /**
   * Binds UI events and user interactions
   */
  bindEvents() {
    // 1. Window controls
    const btnDock = document.getElementById('dp-btn-toggle-dock');
    if (btnDock) {
      btnDock.addEventListener('click', () => {
        if (this.dockMode === 'docked') {
          if (this.app && this.app.activeWorkstation === 'delta') {
            this.app.switchWorkstation('default');
          }
          this.setDockMode('floating', true);
          this.show();
        } else {
          if (this.app) {
            this.app.switchWorkstation('delta');
          } else {
            this.setDockMode('docked');
          }
        }
      });
    }

    const btnMin = document.getElementById('dp-btn-minimize');
    if (btnMin) {
      btnMin.addEventListener('click', () => {
        this.isMinimized = !this.isMinimized;
        const body = document.getElementById('dp-pendant-body');
        if (body) body.style.display = this.isMinimized ? 'none' : 'flex';
      });
    }

    const btnClose = document.getElementById('dp-btn-close');
    if (btnClose) {
      btnClose.addEventListener('click', () => this.hide());
    }

    // Dragging support for floating window
    const handle = document.getElementById('dp-drag-handle');
    if (handle) {
      handle.addEventListener('mousedown', (e) => {
        if (this.dockMode !== 'floating') return;
        this.isDragging = true;
        const rect = this.floatingHost.getBoundingClientRect();
        this.dragOffset.x = e.clientX - rect.left;
        this.dragOffset.y = e.clientY - rect.top;
      });

      window.addEventListener('mousemove', (e) => {
        if (!this.isDragging || this.dockMode !== 'floating') return;
        let nx = e.clientX - this.dragOffset.x;
        let ny = e.clientY - this.dragOffset.y;
        nx = Math.max(10, Math.min(window.innerWidth - 700, nx));
        ny = Math.max(10, Math.min(window.innerHeight - 200, ny));
        this.windowPos.x = nx;
        this.windowPos.y = ny;
        this.floatingHost.style.left = `${nx}px`;
        this.floatingHost.style.top = `${ny}px`;
        this.floatingHost.style.right = 'auto';
      });

      window.addEventListener('mouseup', () => {
        this.isDragging = false;
      });
    }

    const dpRoot = document.getElementById('delta-teach-pendant');

    // 2. Coordinate Frame Pills, Gizmo Toggle & UF#1 Config
    if (dpRoot) {
      const btnToggleCoordPanel = dpRoot.querySelector('#dp-btn-toggle-coord-panel');
      if (btnToggleCoordPanel) {
        btnToggleCoordPanel.addEventListener('click', () => {
          this.showCoordSelector = !this.showCoordSelector;
          this.syncCoordToggleUI();
          this.setPrompt(
            this.showCoordSelector
              ? 'Đã HIỆN bảng chọn hệ tọa độ tùy chỉnh (BASE, JOINT, WORLD, TOOL, USER).'
              : 'Đã ẨN bảng chọn hệ tọa độ tùy chỉnh (bấm nút trên để mở lại).',
            'info'
          );
        });
      }

      dpRoot.querySelectorAll('#dp-coord-pill-bar .coord-pill-btn').forEach(btn => {
        btn.addEventListener('click', () => {
          this.setCoordinateMode(btn.dataset.coord);
        });
      });

      const btnGizmo = dpRoot.querySelector('#dp-btn-toggle-gizmo');
      if (btnGizmo) {
        btnGizmo.addEventListener('click', () => {
          this.showCoordGizmo = !this.showCoordGizmo;
          this.syncCoordToggleUI();
          this.updateCoordGizmo();
          this.app?.markSceneDirty?.();
          this.setPrompt(`Hiển thị trục tọa độ 3D Delta: ${this.showCoordGizmo ? 'BẬT' : 'ẨN'}`, 'info');
        });
      }

      const syncDeltaUF = () => {
        const iy = dpRoot.querySelector('#dp-uf-yaw');
        const ip = dpRoot.querySelector('#dp-uf-pitch');
        const ir = dpRoot.querySelector('#dp-uf-roll');
        this.userFrame.yaw = parseFloat(iy?.value || 0) || 0;
        this.userFrame.pitch = parseFloat(ip?.value || 0) || 0;
        this.userFrame.roll = parseFloat(ir?.value || 0) || 0;
        this.userFrame.preset = 'CUSTOM';
        dpRoot.querySelectorAll('#dp-user-frame-bar .uf-preset-btn').forEach(b => b.classList.remove('active'));
        this.updateCoordGizmo();
        this.app?.markSceneDirty?.();
      };

      ['#dp-uf-yaw', '#dp-uf-pitch', '#dp-uf-roll'].forEach(sel => {
        const inp = dpRoot.querySelector(sel);
        if (inp) inp.addEventListener('input', syncDeltaUF);
      });

      dpRoot.querySelectorAll('#dp-user-frame-bar .uf-preset-btn').forEach(btn => {
        btn.addEventListener('click', () => {
          const presetKey = btn.dataset.preset;
          const p = USER_FRAME_PRESETS[presetKey];
          if (!p) return;
          this.userFrame = { yaw: p.yaw, pitch: p.pitch, roll: p.roll, preset: presetKey };
          const iy = dpRoot.querySelector('#dp-uf-yaw');
          const ip = dpRoot.querySelector('#dp-uf-pitch');
          const ir = dpRoot.querySelector('#dp-uf-roll');
          if (iy) iy.value = p.yaw;
          if (ip) ip.value = p.pitch;
          if (ir) ir.value = p.roll;
          dpRoot.querySelectorAll('#dp-user-frame-bar .uf-preset-btn').forEach(b => {
            b.classList.toggle('active', b.dataset.preset === presetKey);
          });
          this.updateCoordGizmo();
          this.app?.markSceneDirty?.();
          this.setPrompt(`User Frame UF#1 đặt theo mẫu [${p.label}] (Yaw=${p.yaw}°, Pitch=${p.pitch}°, Roll=${p.roll}°).`, 'info');
        });
      });

      // 2b. Step Size Buttons (Dynamic mm or deg)
      dpRoot.querySelectorAll('.dp-step-btn').forEach(btn => {
        btn.addEventListener('click', () => {
          dpRoot.querySelectorAll('.dp-step-btn').forEach(b => b.classList.remove('active'));
          btn.classList.add('active');
          if (this.currentCoord === 'JOINT') {
            this.jogAngleStep = parseFloat(btn.dataset.deg) || 2.0;
            this.setPrompt(`Bước góc khớp đã đặt: ${this.jogAngleStep}°`, 'info');
          } else {
            this.jogStep = parseFloat(btn.dataset.step) || 10.0;
            this.setPrompt(`Bước dịch chuyển Jog đã đặt: ${this.jogStep} mm`, 'info');
          }
        });
      });

      // 3. Multi-Axis Jog Keys (Press & Hold Continuous Jogging + Single Click)
      const stopDeltaJog = (btn) => {
        if (btn) btn.classList.remove('active');
        if (this.activeJogInterval) {
          clearInterval(this.activeJogInterval);
          this.activeJogInterval = null;
        }
      };

      dpRoot.querySelectorAll('.dp-jog-btn').forEach(btn => {
        const axisIdx = parseInt(btn.dataset.axisIdx, 10);
        const dir = parseFloat(btn.dataset.dir);

        const startJog = (e) => {
          e.preventDefault();
          stopDeltaJog(btn);
          btn.classList.add('active');
          this.performJogStep(axisIdx, dir);

          this.activeJogInterval = setInterval(() => {
            if (this.isAutoRunning) {
              stopDeltaJog(btn);
              return;
            }
            this.performJogStep(axisIdx, dir);
          }, 65);
        };

        const endJog = (e) => {
          e.preventDefault();
          stopDeltaJog(btn);
        };

        btn.addEventListener('mousedown', startJog);
        btn.addEventListener('mouseup', endJog);
        btn.addEventListener('mouseleave', endJog);
        btn.addEventListener('touchstart', startJog, { passive: false });
        btn.addEventListener('touchend', endJog, { passive: false });
      });

      window.addEventListener('mouseup', () => {
        if (this.activeJogInterval) {
          clearInterval(this.activeJogInterval);
          this.activeJogInterval = null;
          dpRoot.querySelectorAll('.dp-jog-btn.active').forEach(b => b.classList.remove('active'));
        }
      });

      const btnColMode = dpRoot.querySelector('#dp-btn-col-mode');
      if (btnColMode) {
        btnColMode.addEventListener('click', () => {
          const ce = this.app?.collisionEngine;
          if (!ce) return;
          const nextMode = ce.mode === 'FSU_GUARD' ? 'SHOCK_LOCK' : 'FSU_GUARD';
          ce.setMode(nextMode);
          this.setPrompt(`Chế độ bảo vệ va chạm Delta: [${nextMode}]`, 'info');
        });
      }

      const btnColReset = dpRoot.querySelector('#dp-btn-col-reset');
      if (btnColReset) {
        btnColReset.addEventListener('click', () => {
          this.app?.collisionEngine?.resetAlarm('delta');
          this.setPrompt('Đã RESET khóa va chạm Robot Delta. Có thể Jog lùi ra an toàn!', 'success');
        });
      }

      const btnColZones = dpRoot.querySelector('#dp-btn-col-zones');
      if (btnColZones) {
        btnColZones.addEventListener('click', () => {
          const ce = this.app?.collisionEngine;
          if (!ce) return;
          ce.setSafetyZonesVisible(!ce.showSafetyZones);
        });
      }

      this.syncCollisionStrip();
    }

    // 4. Vacuum Gripper Toggle
    const btnVac = document.getElementById('dp-btn-toggle-vacuum');
    if (btnVac) {
      btnVac.addEventListener('click', () => {
        this.toggleVacuum();
      });
    }

    // 5. Point Memory Selection
    ['PICK', 'PLACE', 'SAFE'].forEach(key => {
      const card = document.getElementById(`dp-pt-card-${key}`);
      if (card) {
        card.addEventListener('click', () => {
          this.selectPointMemory(key);
        });
      }
    });

    // 6. Teach Current Pos Button
    const btnTeach = document.getElementById('dp-btn-teach-current');
    if (btnTeach) {
      btnTeach.addEventListener('click', () => {
        this.teachCurrentPositionToMemory();
        this.saveToLocalStorage();
      });
    }

    // 7. Goto Point Button
    const btnGoto = document.getElementById('dp-btn-goto-point');
    if (btnGoto) {
      btnGoto.addEventListener('click', () => {
        this.moveDirectlyToPoint(this.pointMemory[this.selectedPointKey]);
      });
    }

    // 8. Manual Inputs Save
    const btnSaveInputs = document.getElementById('dp-btn-save-inputs');
    if (btnSaveInputs) {
      btnSaveInputs.addEventListener('click', () => {
        this.saveManualPointInputs();
        this.saveToLocalStorage();
      });
    }

    // 9. CPM Slider
    const sliderCpm = document.getElementById('dp-slider-cpm');
    if (sliderCpm) {
      sliderCpm.addEventListener('input', () => {
        this.cpm = parseInt(sliderCpm.value, 10) || 60;
        const dispCpm = document.getElementById('dp-disp-cpm');
        const dispPeriod = document.getElementById('dp-disp-period');
        if (dispCpm) dispCpm.textContent = `${this.cpm} CPM`;
        if (dispPeriod) dispPeriod.textContent = `(${(60 / this.cpm).toFixed(2)} giây/chu kỳ)`;
      });
    }

    // 10. Auto Run Buttons
    const btnAuto = document.getElementById('dp-btn-auto-run');
    if (btnAuto) {
      btnAuto.addEventListener('click', () => {
        this.startAutoRun();
      });
    }

    const btnSingle = document.getElementById('dp-btn-single-cycle');
    if (btnSingle) {
      btnSingle.addEventListener('click', () => {
        this.startSingleCycle();
      });
    }

    const btnStop = document.getElementById('dp-btn-stop-cycle');
    if (btnStop) {
      btnStop.addEventListener('click', () => {
        this.stopCycle();
      });
    }

    const btnResetTray = document.getElementById('dp-btn-reset-tray');
    if (btnResetTray) {
      btnResetTray.addEventListener('click', () => {
        this.resetTrayWorkpieces();
      });
    }

    const btnMatlab = document.getElementById('dp-btn-matlab-plot');
    if (btnMatlab) {
      btnMatlab.addEventListener('click', () => {
        if (this.app.matlabPlotter) {
          this.app.matlabPlotter.open();
        }
      });
    }

    this.bindTpEvents();
  }

  setCoordinateMode(mode) {
    if (!DELTA_COORD_MODES.includes(mode)) return;
    this.currentCoord = mode;
    this.updateCoordUI();
    this.updateLiveDisplay();
    this.updateCoordGizmo();
    this.app?.syncSingularityUI?.('delta');
    this.updateVisionTrackingTelemetry();
    this.app?.markSceneDirty?.();
    const meta = COORD_META[mode];
    this.setPrompt(`Hệ tọa độ Delta đã chuyển sang [${mode}]: ${meta ? meta.desc : ''}`, 'info');
  }

  isPendantVisible() {
    if (this.dockMode === 'docked' && this.container) {
      if (this.container.id === 'workstation-container') {
        return !this.container.hidden && this.container.style.display !== 'none';
      }
      return true;
    }
    return Boolean(this.floatingHost && this.floatingHost.style.display !== 'none');
  }

  updateCoordGizmo() {
    if (!this.coordGizmo || !this.deltaRobot) return;
    const shouldShow = this.showCoordGizmo && this.isPendantVisible();
    this.coordGizmo.setVisible(shouldShow);
    if (!shouldShow) return;

    const basis = getDeltaFrameBasis(this.deltaRobot, this.currentCoord, this.userFrame);
    if (basis) {
      this.coordGizmo.updateFromBasis(basis, this.currentCoord);
    }
  }

  syncCoordToggleUI() {
    const dpRoot = document.getElementById('delta-teach-pendant');
    if (!dpRoot) return;
    const panel = dpRoot.querySelector('#dp-coord-custom-panel');
    if (panel) panel.style.display = this.showCoordSelector ? 'flex' : 'none';
    const btnPanel = dpRoot.querySelector('#dp-btn-toggle-coord-panel');
    if (btnPanel) {
      btnPanel.classList.toggle('active', !this.showCoordSelector);
      btnPanel.textContent = this.showCoordSelector ? '👁️ Ẩn Tọa Độ' : '🧭 Chọn Tọa Độ';
    }
    const btnGizmo = dpRoot.querySelector('#dp-btn-toggle-gizmo');
    if (btnGizmo) {
      btnGizmo.classList.toggle('active', this.showCoordGizmo);
      btnGizmo.textContent = this.showCoordGizmo ? '🧭 Trục 3D: BẬT' : '🚫 Trục 3D: ẨN';
    }
  }

  updateCoordUI() {
    const dpRoot = document.getElementById('delta-teach-pendant');
    if (!dpRoot) return;

    const meta = COORD_META[this.currentCoord] || COORD_META.BASE;
    dpRoot.querySelectorAll('#dp-coord-pill-bar .coord-pill-btn').forEach(btn => {
      btn.classList.toggle('active', btn.dataset.coord === this.currentCoord);
    });

    const infoBar = dpRoot.querySelector('#dp-coord-info-bar');
    if (infoBar) infoBar.textContent = meta.desc;

    const ufBar = dpRoot.querySelector('#dp-user-frame-bar');
    if (ufBar) ufBar.style.display = (this.currentCoord === 'USER') ? 'flex' : 'none';

    const keys = meta.deltaKeys;
    const names = meta.deltaAxisNames;
    const tags = meta.deltaTags;
    for (let i = 0; i < 4; i++) {
      const box = dpRoot.querySelector(`#dp-axis-box-${i}`);
      const nameEl = dpRoot.querySelector(`#dp-axis-name-${i}`);
      const bNeg = dpRoot.querySelector(`#dp-jog-${i}-neg`);
      const bPos = dpRoot.querySelector(`#dp-jog-${i}-pos`);
      if (nameEl) nameEl.textContent = names[i];
      if (bNeg) bNeg.textContent = `[${keys[i][0]}]`;
      if (bPos) bPos.textContent = `[${keys[i][1]}]`;
      if (box) {
        box.classList.remove('axis-x', 'axis-y', 'axis-z', 'axis-j', 'axis-w');
        box.classList.add(`axis-${tags[i] || 'x'}`);
      }
    }

    const isJoint = (this.currentCoord === 'JOINT');
    const stepLbl = dpRoot.querySelector('#dp-step-label');
    if (stepLbl) stepLbl.textContent = isJoint ? 'BƯỚC GÓC:' : 'BƯỚC (STEP):';

    const steps = isJoint ? [0.5, 2, 5] : [1, 10, 50];
    steps.forEach((val, idx) => {
      const btn = dpRoot.querySelector(`#dp-step-${idx}`);
      if (btn) {
        btn.textContent = isJoint ? `${val}°` : `${val} mm`;
        const isActive = isJoint ? (Math.abs(this.jogAngleStep - val) < 1e-4) : (Math.abs(this.jogStep - val) < 1e-4);
        btn.classList.toggle('active', isActive);
      }
    });
  }

  /**
   * Performs a single Jog step in the active coordinate system
   */
  performJogStep(axisIdx, dir) {
    if (this.isAutoRunning) {
      this.setPrompt("Không thể Jog khi đang chạy chu trình tự động (AUTO RUN)! Nhấn [STOP] trước.", "warning");
      return;
    }

    if (this.app?.autoDemoMode) {
      this.app.pauseAutoDemoFromTeach?.();
    }

    const origPos = { ...this.currentPos };
    const origYaw = this.currentYaw;
    const origAngles = { ...this.currentAngles };
    let candRes = null;

    const applyFn = () => {
      candRes = computeDeltaJogTarget(
        this.kinematics,
        origPos,
        origYaw,
        this.currentCoord,
        axisIdx,
        dir,
        this.jogStep,
        this.jogAngleStep,
        this.userFrame
      );
      if (!candRes.success) return false;
      this.currentAngles = candRes.nextAngles;
      this.updateKinematicsPose(candRes.nextPos.x, candRes.nextPos.y, candRes.nextPos.z, candRes.nextYawDeg);
      return true;
    };

    const restoreFn = () => {
      this.currentAngles = origAngles;
      this.updateKinematicsPose(origPos.x, origPos.y, origPos.z, origYaw);
    };

    const interpFn = (t) => {
      if (!candRes || !candRes.success) return;
      const ix = origPos.x + (candRes.nextPos.x - origPos.x) * t;
      const iy = origPos.y + (candRes.nextPos.y - origPos.y) * t;
      const iz = origPos.z + (candRes.nextPos.z - origPos.z) * t;
      const iyaw = origYaw + (candRes.nextYawDeg - origYaw) * t;
      this.updateKinematicsPose(ix, iy, iz, iyaw);
    };

    const ce = this.app?.collisionEngine;
    if (ce) {
      const guardRes = ce.guardMove('delta', applyFn, restoreFn, interpFn);
      if (!guardRes.allowed) {
        if (candRes && !candRes.success) {
          this.setPrompt(candRes.reason || `[LỖI JOG ${this.currentCoord}] Ngoài vùng làm việc!`, "danger");
          return;
        }
        if (this.activeJogInterval) {
          clearInterval(this.activeJogInterval);
          this.activeJogInterval = null;
        }
        this.updateLiveDisplay();
        this.setPrompt(guardRes.message, guardRes.latched ? 'danger' : 'warning');
        return;
      }
      this.updateLiveDisplay();
      if (guardRes.escaping && guardRes.message) {
        this.setPrompt(guardRes.message, 'info');
        return;
      }
    } else {
      if (!applyFn()) {
        this.setPrompt(candRes?.reason || `[LỖI JOG ${this.currentCoord}] Ngoài vùng làm việc!`, "danger");
        return;
      }
      this.updateLiveDisplay();
    }

    const tel = this.app?.singularityEngine?.evaluateRobot?.('delta');
    this.app?.syncSingularityUI?.('delta');
    const meta = COORD_META[this.currentCoord] || COORD_META.BASE;
    const keyName = meta.deltaKeys[axisIdx][dir > 0 ? 1 : 0];
    if (this.currentCoord !== 'JOINT' && tel && (tel.severity === 'SINGULAR' || tel.severity === 'CRITICAL')) {
      this.setPrompt(
        `⚠️ [BIÊN KỲ DỊ DELTA] R=${tel.rMm.toFixed(1)}/250mm | det(J)=${tel.absDetJ.toFixed(4)} — gần biên không gian làm việc!`,
        'warning'
      );
      return;
    }
    this.setPrompt(
      `[${this.currentCoord}] Jog [${keyName}] -> X=${this.currentPos.x.toFixed(1)}, Y=${this.currentPos.y.toFixed(1)}, Z=${this.currentPos.z.toFixed(1)} mm | Yaw=${this.currentYaw.toFixed(1)}°`,
      "info"
    );
  }

  syncCollisionStrip(hit = null) {
    const ce = this.app?.collisionEngine;
    const root = document.getElementById('delta-teach-pendant');
    if (!ce || !root) return;

    const badge = root.querySelector('#dp-col-badge');
    const btnMode = root.querySelector('#dp-btn-col-mode');
    const btnReset = root.querySelector('#dp-btn-col-reset');
    const btnZones = root.querySelector('#dp-btn-col-zones');

    const latched = ce.latchedAlarms.delta;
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

  /**
   * Finds the closest valid OK candy bar on Conveyor 1 near Delta TCP
   */
  findClosestCandyBarForDelta(maxDistM = 0.28) {
    if (!this.deltaRobot || !this.app?.factory?.infeedProducts) {
      return this.app?.physicsEngine?.findReachableInfeedProduct?.(1.24, maxDistM) || null;
    }
    const eePos = this.deltaRobot.getEndEffectorWorldPosition();
    let bestMesh = null;
    let bestDist = Infinity;
    for (const item of this.app.factory.infeedProducts) {
      if (item.picked || item.status === 'NG' || item.isDefective || item.rejected || item.falling || !item.mesh) continue;
      const dx = item.mesh.position.x - eePos.x;
      const dz = item.mesh.position.z - eePos.z;
      const dist = Math.hypot(dx, dz);
      if (dist <= maxDistM && dist < bestDist) {
        bestDist = dist;
        bestMesh = item.mesh;
      }
    }
    if (!bestMesh && this.app?.physicsEngine?.findReachableInfeedProduct) {
      bestMesh = this.app.physicsEngine.findReachableInfeedProduct(1.24, maxDistM);
    }
    return bestMesh;
  }

  /**
   * Toggles the Vacuum Gripper
   */
  toggleVacuum(forceState = null) {
    this.vacuumActive = (forceState !== null) ? forceState : !this.vacuumActive;
    this.vacuumPressureKPa = this.vacuumActive ? -85.0 : 0.0;

    if (this.deltaRobot && this.deltaRobot.setVacuumState) {
      this.deltaRobot.setVacuumState(this.vacuumActive);
    }

    // Attach / release physical workpiece in 3D scene
    if (this.app && this.app.physicsEngine) {
      if (this.vacuumActive) {
        const prod = this.findClosestCandyBarForDelta(0.28);
        if (prod) {
          this.app.physicsEngine.attachDeltaGripper(prod);
        }
      } else {
        this.app.physicsEngine.releaseDeltaGripper();
      }
    }

    this.updateLiveDisplay();
    this.setPrompt(`Giác hút chân không: ${this.vacuumActive ? 'ĐÃ BẬT (ON, -85 kPa)' : 'ĐÃ TẮT (OFF, 0 kPa)'}`, this.vacuumActive ? 'success' : 'info');
  }

  /**
   * Selects an active point memory slot
   */
  selectPointMemory(key) {
    this.selectedPointKey = key;
    ['PICK', 'PLACE', 'SAFE'].forEach(k => {
      const card = document.getElementById(`dp-pt-card-${k}`);
      if (card) {
        card.classList.toggle('active', k === key);
        const radio = card.querySelector('.dp-pt-radio');
        if (radio) radio.classList.toggle('checked', k === key);
      }
    });

    const pt = this.pointMemory[key];
    const inX = document.getElementById('dp-inp-pt-x');
    const inY = document.getElementById('dp-inp-pt-y');
    const inZ = document.getElementById('dp-inp-pt-z');
    if (inX) inX.value = pt.x;
    if (inY) inY.value = pt.y;
    if (inZ) inZ.value = pt.z;

    this.setPrompt(`Đang chọn: ${pt.name}`, 'info');
  }

  /**
   * Synchronizes Point Memory (PICK/PLACE/SAFE) into FANUC TP Position Registers (P[3]/P[5]/P[1])
   */
  syncPointMemoryToRegisters() {
    const map = { SAFE: 1, PICK: 3, PLACE: 5 };
    for (const [key, regId] of Object.entries(map)) {
      const pm = this.pointMemory[key];
      const reg = this.positionRegisters.find(p => p.id === regId);
      if (pm && reg) {
        reg.x = pm.x;
        reg.y = pm.y;
        reg.z = pm.z;
      }
    }
    if (this.activeTpTab === 'POSITIONS') {
      this.renderTpPositionsView();
    }
  }

  /**
   * Synchronizes FANUC TP Position Registers (P[1]/P[3]/P[5]) back into Point Memory (SAFE/PICK/PLACE)
   */
  syncRegistersToPointMemory() {
    const map = { 1: 'SAFE', 3: 'PICK', 5: 'PLACE' };
    for (const [regIdStr, key] of Object.entries(map)) {
      const reg = this.positionRegisters.find(p => p.id === Number(regIdStr));
      const pm = this.pointMemory[key];
      if (reg && pm) {
        pm.x = reg.x;
        pm.y = reg.y;
        pm.z = reg.z;
        const elX = document.getElementById(`dp-val-${key.toLowerCase()}-x`);
        const elY = document.getElementById(`dp-val-${key.toLowerCase()}-y`);
        const elZ = document.getElementById(`dp-val-${key.toLowerCase()}-z`);
        if (elX) elX.textContent = pm.x;
        if (elY) elY.textContent = pm.y;
        if (elZ) elZ.textContent = pm.z;
      }
    }
  }

  /**
   * Teaches the current (X, Y, Z) coordinates to the selected memory slot
   */
  teachCurrentPositionToMemory() {
    const pt = this.pointMemory[this.selectedPointKey];
    pt.x = Number(this.currentPos.x.toFixed(1));
    pt.y = Number(this.currentPos.y.toFixed(1));
    pt.z = Number(this.currentPos.z.toFixed(1));

    // Update displays
    const elX = document.getElementById(`dp-val-${this.selectedPointKey.toLowerCase()}-x`);
    const elY = document.getElementById(`dp-val-${this.selectedPointKey.toLowerCase()}-y`);
    const elZ = document.getElementById(`dp-val-${this.selectedPointKey.toLowerCase()}-z`);
    if (elX) elX.textContent = pt.x;
    if (elY) elY.textContent = pt.y;
    if (elZ) elZ.textContent = pt.z;

    this.syncPointMemoryToRegisters();
    this.selectPointMemory(this.selectedPointKey);
    this.setPrompt(`[DẠY ĐIỂM THÀNH CÔNG] Đã lưu tọa độ hiện tại vào ${pt.name}: X=${pt.x}, Y=${pt.y}, Z=${pt.z} mm`, 'success');
  }

  /**
   * Saves manually entered coordinates from text inputs
   */
  saveManualPointInputs() {
    const inX = parseFloat(document.getElementById('dp-inp-pt-x').value) || 0;
    const inY = parseFloat(document.getElementById('dp-inp-pt-y').value) || 0;
    const inZ = parseFloat(document.getElementById('dp-inp-pt-z').value) || -450;

    const ws = this.kinematics.checkWorkspace(inX, inY, inZ);
    if (!ws.valid) {
      this.setPrompt(`[TỌA ĐỘ NGOÀI VÙNG]: ${ws.reason}`, 'danger');
      return;
    }

    const pt = this.pointMemory[this.selectedPointKey];
    pt.x = inX;
    pt.y = inY;
    pt.z = inZ;

    const elX = document.getElementById(`dp-val-${this.selectedPointKey.toLowerCase()}-x`);
    const elY = document.getElementById(`dp-val-${this.selectedPointKey.toLowerCase()}-y`);
    const elZ = document.getElementById(`dp-val-${this.selectedPointKey.toLowerCase()}-z`);
    if (elX) elX.textContent = pt.x;
    if (elY) elY.textContent = pt.y;
    if (elZ) elZ.textContent = pt.z;

    this.syncPointMemoryToRegisters();
    this.setPrompt(`Đã cập nhật tọa độ thủ công cho ${pt.name}: X=${pt.x}, Y=${pt.y}, Z=${pt.z} mm`, 'success');
  }

  /**
   * Moves Delta robot smoothly to a target memory point
   */
  async moveDirectlyToPoint(targetPoint, durationSec = 0.5) {
    if (this.isAutoRunning) return;
    const startX = this.currentPos.x;
    const startY = this.currentPos.y;
    const startZ = this.currentPos.z;

    const steps = 30;
    const dt = (durationSec * 1000) / steps;

    for (let i = 1; i <= steps; i++) {
      const u = i / steps;
      // Quintic smoothstep
      const ease = u * u * u * (10 - 15 * u + 6 * u * u);
      const nx = startX + (targetPoint.x - startX) * ease;
      const ny = startY + (targetPoint.y - startY) * ease;
      const nz = startZ + (targetPoint.z - startZ) * ease;

      this.updateKinematicsPose(nx, ny, nz);
      this.updateLiveDisplay();
      await new Promise(r => setTimeout(r, dt));
    }

    this.setPrompt(`Đã di chuyển tới điểm: ${targetPoint.name}`, 'success');
  }

  /**
   * Starts High-Speed Inverted-U Gate Trajectory Continuous Auto Run
   */
  async startAutoRun() {
    if (this.isAutoRunning) return;
    if (this.app?.autoDemoMode) {
      this.app.pauseAutoDemoFromTeach?.();
    }
    this.app?.collisionEngine?.resetAlarm('delta');
    if (this.app?.robotCollisions) this.app.robotCollisions.delta = false;
    if (this.deltaRobot) {
      const c = this.deltaRobot.getDeltaCartesian();
      const a = this.deltaRobot.getJointAngles();
      this.currentPos = { x: c.x, y: c.y, z: c.z };
      this.currentYaw = a.yaw ?? this.currentYaw;
      this.currentAngles = { theta1: a.m1, theta2: a.m2, theta3: a.m3 };
    }

    this.isAutoRunning = true;
    this.cycleAborted = false;

    const btnAuto = document.getElementById('dp-btn-auto-run');
    if (btnAuto) btnAuto.classList.add('running');
    const pill = document.getElementById('dp-header-status-pill');
    if (pill) {
      pill.textContent = 'RUNNING (AUTO)';
      pill.className = 'dp-status-pill running';
    }

    this.setPrompt(`[AUTO RUN BẮT ĐẦU] Tốc độ chu kỳ: ${this.cpm} CPM. Đang thực hiện quỹ đạo chữ U ngược...`, 'success');

    while (this.isAutoRunning && !this.cycleAborted) {
      const startTime = performance.now();
      await this.executeGatePickAndPlaceCycle();
      this.cycleCount++;
      const elCount = document.getElementById('dp-disp-cycle-count');
      if (elCount) elCount.textContent = this.cycleCount;

      this.cycleTimeMs = Math.round(performance.now() - startTime);

      // Brief pause matching CPM target
      const targetPeriodMs = (60.0 / this.cpm) * 1000.0;
      const remainMs = Math.max(10, targetPeriodMs - this.cycleTimeMs);
      await new Promise(r => setTimeout(r, remainMs));
    }

    if (btnAuto) btnAuto.classList.remove('running');
    if (pill) {
      pill.textContent = 'STANDBY';
      pill.className = 'dp-status-pill';
    }
    this.highlightStage('');
    this.setPrompt("Đã dừng chu trình tự động (AUTO RUN STOPPED).", 'info');
  }

  /**
   * Runs exactly 1 Single Pick & Place Cycle
   */
  async startSingleCycle() {
    if (this.isAutoRunning) return;
    if (this.app?.autoDemoMode) {
      this.app.pauseAutoDemoFromTeach?.();
    }
    this.app?.collisionEngine?.resetAlarm('delta');
    if (this.app?.robotCollisions) this.app.robotCollisions.delta = false;
    if (this.deltaRobot) {
      const c = this.deltaRobot.getDeltaCartesian();
      const a = this.deltaRobot.getJointAngles();
      this.currentPos = { x: c.x, y: c.y, z: c.z };
      this.currentYaw = a.yaw ?? this.currentYaw;
      this.currentAngles = { theta1: a.m1, theta2: a.m2, theta3: a.m3 };
    }

    this.isSingleCycle = true;
    this.cycleAborted = false;

    const pill = document.getElementById('dp-header-status-pill');
    if (pill) {
      pill.textContent = 'RUNNING (SINGLE)';
      pill.className = 'dp-status-pill running';
    }

    this.setPrompt("[SINGLE CYCLE] Đang thực thi 1 chu trình gắp thả mẫu...", 'info');
    await this.executeGatePickAndPlaceCycle();
    this.cycleCount++;
    const elCount = document.getElementById('dp-disp-cycle-count');
    if (elCount) elCount.textContent = this.cycleCount;

    this.isSingleCycle = false;
    if (pill) {
      pill.textContent = 'STANDBY';
      pill.className = 'dp-status-pill';
    }
    this.highlightStage('');
    this.setPrompt("[SINGLE CYCLE HOÀN TẤT] Gắp thả thành công 1 phôi vào khay chứa!", 'success');
  }

  /**
   * Stops active cycle immediately
   */
  stopCycle() {
    this.isAutoRunning = false;
    this.isSingleCycle = false;
    this.cycleAborted = true;
    this.toggleVacuum(false);
    this.highlightStage('');
    this.setPrompt("Đã phát lệnh DỪNG (STOP) khẩn cấp!", 'warning');
  }

  /**
   * Resets workpieces in the receiving tray
   */
  resetTrayWorkpieces() {
    this.cycleCount = 0;
    const elCount = document.getElementById('dp-disp-cycle-count');
    if (elCount) elCount.textContent = '0';
    if (this.app && this.app.factory && this.app.factory.resetConveyorItems) {
      this.app.factory.resetConveyorItems();
    }
    this.setPrompt("Đã làm sạch khay chứa và reset bộ đếm chu kỳ về 0.", 'info');
  }

  /**
   * Core High-Speed Inverted-U Gate Trajectory Execution (7 Steps)
   */
  async executeGatePickAndPlaceCycle() {
    const pick = this.pointMemory.PICK;
    const place = this.pointMemory.PLACE;
    const safe = this.pointMemory.SAFE;
    const zSafe = safe.z;

    // Total nominal duration based on CPM
    const cycleDurationSec = 60.0 / this.cpm;
    // Step segment durations (seconds)
    const tLift = cycleDurationSec * 0.12;
    const tFly = cycleDurationSec * 0.28;
    const tLower = cycleDurationSec * 0.12;
    const tGrip = cycleDurationSec * 0.08;

    const sleep = (ms) => new Promise(r => setTimeout(r, ms));

    // -------------------------------------------------------------
    // 1. Nhấc lên độ cao an toàn (Z_safe) từ vị trí hiện tại
    // -------------------------------------------------------------
    this.highlightStage('dp-stg-1');
    await this.interpolateMove(this.currentPos.x, this.currentPos.y, zSafe, tLift);
    if (this.cycleAborted) return;

    // -------------------------------------------------------------
    // 2. Lao nhanh theo phương ngang tới phía trên điểm Pick
    // -------------------------------------------------------------
    this.highlightStage('dp-stg-2');
    await this.interpolateMove(pick.x, pick.y, zSafe, tFly);
    if (this.cycleAborted) return;

    // -------------------------------------------------------------
    // 3. Hạ xuống điểm Pick, kích hoạt Vacuum
    // -------------------------------------------------------------
    this.highlightStage('dp-stg-3');
    await this.interpolateMove(pick.x, pick.y, pick.z, tLower);
    this.toggleVacuum(true);
    await sleep(tGrip * 1000);
    if (this.cycleAborted) return;

    // -------------------------------------------------------------
    // 4. Nhấc phôi lên độ cao Z_safe
    // -------------------------------------------------------------
    this.highlightStage('dp-stg-4');
    await this.interpolateMove(pick.x, pick.y, zSafe, tLift);
    if (this.cycleAborted) return;

    // -------------------------------------------------------------
    // 5. Di chuyển ngang đến khay Place (với vòm cong nhẹ apex)
    // -------------------------------------------------------------
    this.highlightStage('dp-stg-5');
    await this.interpolateMove(place.x, place.y, zSafe, tFly);
    if (this.cycleAborted) return;

    // -------------------------------------------------------------
    // 6. Hạ xuống điểm Place, ngắt Vacuum nhả phôi vào khay
    // -------------------------------------------------------------
    this.highlightStage('dp-stg-6');
    await this.interpolateMove(place.x, place.y, place.z, tLower);
    this.toggleVacuum(false);
    await sleep(tGrip * 1000);
    if (this.cycleAborted) return;

    // -------------------------------------------------------------
    // 7. Trở về vị trí Safe trên cao
    // -------------------------------------------------------------
    this.highlightStage('dp-stg-7');
    await this.interpolateMove(safe.x, safe.y, safe.z, tLift);
  }

  /**
   * Smooth quintic polynomial interpolation between current (X,Y,Z,Yaw) and target
   */
  async interpolateMove(tx, ty, tz, durationSec, targetYaw = null) {
    const sx = this.currentPos.x;
    const sy = this.currentPos.y;
    const sz = this.currentPos.z;
    const sYaw = this.currentYaw;
    const tYaw = (targetYaw !== null && targetYaw !== undefined) ? targetYaw : sYaw;

    const steps = Math.max(10, Math.round(durationSec * 60));
    const dt = (durationSec * 1000) / steps;

    for (let i = 1; i <= steps; i++) {
      if (this.cycleAborted || this.tpAborted) return;
      const u = i / steps;
      const ease = u * u * u * (10.0 - 15.0 * u + 6.0 * u * u);
      const nx = sx + (tx - sx) * ease;
      const ny = sy + (ty - sy) * ease;
      const nz = sz + (tz - sz) * ease;
      const nYaw = sYaw + (tYaw - sYaw) * ease;

      this.updateKinematicsPose(nx, ny, nz, nYaw);
      this.updateLiveDisplay();
      await new Promise(r => setTimeout(r, dt));
    }
  }

  async interpolateMoveWithYaw(tx, ty, tz, tYaw, durationSec) {
    return this.interpolateMove(tx, ty, tz, durationSec, tYaw);
  }

  // ===========================================================================
  // FANUC R-30iB TP PROGRAMMING, POSITION REGISTERS P[1..12] & AUTO LIVE TRACE
  // ===========================================================================

  escapeHtml(str) {
    return String(str).replace(/&/g, '&amp;').replace(/</g, '&lt;').replace(/>/g, '&gt;');
  }

  formatTpSyntaxHtml(line) {
    const raw = String(line || '');
    const t = raw.trim();
    if (!t || t.startsWith('!') || t.startsWith('//')) {
      return `<span class="tp-kw-comment">${this.escapeHtml(raw)}</span>`;
    }
    const cmtMatch = raw.match(/^(.*?)(\s*;\s*!.*)$/);
    const codePart = cmtMatch ? cmtMatch[1] : raw;
    const cmtPart = cmtMatch ? `<span class="tp-kw-comment">${this.escapeHtml(cmtMatch[2])}</span>` : '';
    const esc = this.escapeHtml(codePart);
    const ct = codePart.trim();

    if (/^(VISION|TRACKING)\b/i.test(ct)) {
      return esc
        .replace(/\b(VISION|RUN_FIND|GET_OFFSET|TRACKING|START|END)\b/gi, '<span class="tp-kw-vision">$1</span>')
        .replace(/(VR\[\d+\]|LNTK\[\d+\]|LBL\[\d+\])/gi, '<span class="tp-kw-reg">$1</span>') + cmtPart;
    }
    if (/^(J|L|TRACK_PICK)\b/i.test(ct)) {
      return esc
        .replace(/^(J|L|TRACK_PICK)\b/i, '<span class="tp-kw-motion">$1</span>')
        .replace(/(P\[\d+[^\]]*\]|VOFFSET,VR\[\d+\]|Offset,PR\[R\[\d+\]\]|VR\[\d+\]|PR\[[^\]]+\])/gi, '<span class="tp-kw-reg">$1</span>') + cmtPart;
    }
    if (/^(RO|DO|DI)\[\d+\]/i.test(ct)) {
      return `<span class="tp-kw-io">${esc}</span>${cmtPart}`;
    }
    if (/^(LBL|JMP|IF|WAIT|END)\b/i.test(ct)) {
      return esc
        .replace(/\b(LBL|JMP|IF|WAIT|END)\b/gi, '<span class="tp-kw-ctrl">$1</span>')
        .replace(/(R\[\d+\]|DI\[\d+\])/gi, '<span class="tp-kw-reg">$1</span>') + cmtPart;
    }
    if (/^(R\[\d+\]|UFRAME_NUM|UTOOL_NUM)/i.test(ct)) {
      return `<span class="tp-kw-reg">${esc}</span>${cmtPart}`;
    }
    return esc + cmtPart;
  }

  bindTpEvents() {
    const root = document.getElementById('delta-teach-pendant');
    if (!root) return;

    root.querySelectorAll('#dp-tp-tabs .dp-tp-tab-btn').forEach(btn => {
      btn.addEventListener('click', () => {
        this.switchTpTab(btn.dataset.tptab);
      });
    });

    const btnExpand = root.querySelector('#dp-tp-btn-expand');
    if (btnExpand) {
      btnExpand.addEventListener('click', () => {
        this.isTpLcdExpanded = !this.isTpLcdExpanded;
        const card = root.querySelector('#dp-tp-lcd-card');
        if (card) card.classList.toggle('is-expanded', this.isTpLcdExpanded);
        btnExpand.textContent = this.isTpLcdExpanded ? '⤡ THU GỌN' : '⤢ MỞ RỘNG';
      });
    }

    const btnRunOnce = root.querySelector('#dp-tp-btn-run-once');
    if (btnRunOnce) btnRunOnce.addEventListener('click', () => this.runTpProgram({ loop: false }));

    const btnRunLoop = root.querySelector('#dp-tp-btn-run-loop');
    if (btnRunLoop) btnRunLoop.addEventListener('click', () => this.runTpProgram({ loop: true }));

    const btnStep = root.querySelector('#dp-tp-btn-step');
    if (btnStep) btnStep.addEventListener('click', () => this.stepTpForward());

    const btnStop = root.querySelector('#dp-tp-btn-stop');
    if (btnStop) btnStop.addEventListener('click', () => this.stopTpProgram());

    const btnToggleRaw = root.querySelector('#dp-tp-btn-toggle-raw');
    if (btnToggleRaw) {
      btnToggleRaw.addEventListener('click', () => {
        this.isTpRawEdit = !this.isTpRawEdit;
        this.renderTpCodeView();
      });
    }

    const btnDelLine = root.querySelector('#dp-tp-btn-del-line');
    if (btnDelLine) {
      btnDelLine.addEventListener('click', () => {
        const prog = this.tpPrograms[this.currentTpName];
        if (!prog || prog.lines.length <= 1 || this.isTpRunning) return;
        prog.lines.splice(this.tpCursorLine, 1);
        if (this.tpCursorLine >= prog.lines.length) {
          this.tpCursorLine = prog.lines.length - 1;
        }
        this.saveToLocalStorage();
        this.renderTpCodeView();
        this.setPrompt(`Đã xóa dòng ${this.tpCursorLine + 1} khỏi [${this.currentTpName}].`, 'info');
      });
    }

    root.querySelectorAll('#dp-tp-cmd-bar .dp-tp-cmd-chip').forEach(chip => {
      chip.addEventListener('click', () => {
        const cmd = chip.dataset.cmd;
        if (!cmd) return;
        if (this.isTpRawEdit) {
          const ta = document.getElementById('dp-tp-raw-textarea');
          if (ta) {
            const pos = ta.selectionStart ?? ta.value.length;
            const prefix = (pos > 0 && ta.value[pos - 1] !== '\n') ? '\n' : '';
            ta.value = ta.value.slice(0, pos) + prefix + cmd + '\n' + ta.value.slice(pos);
            ta.focus();
          }
          return;
        }
        const prog = this.tpPrograms[this.currentTpName];
        if (!prog) return;
        const insertAt = Math.min(prog.lines.length, this.tpCursorLine + 1);
        prog.lines.splice(insertAt, 0, cmd);
        this.tpCursorLine = insertAt;
        this.saveToLocalStorage();
        this.renderTpCodeView();
        this.setPrompt(`Đã chèn lệnh FANUC TP vào dòng ${insertAt + 1}: ${cmd}`, 'success');
      });
    });
  }

  switchTpTab(tabKey) {
    this.activeTpTab = tabKey;
    const root = document.getElementById('delta-teach-pendant');
    if (!root) return;

    root.querySelectorAll('#dp-tp-tabs .dp-tp-tab-btn').forEach(b => {
      b.classList.toggle('active', b.dataset.tptab === tabKey);
    });

    const panes = {
      PROGRAM: 'dp-tp-pane-program',
      JOBS: 'dp-tp-pane-jobs',
      POSITIONS: 'dp-tp-pane-positions',
      PI_AUTO: 'dp-tp-pane-piauto'
    };
    for (const [k, id] of Object.entries(panes)) {
      const el = root.querySelector(`#${id}`);
      if (el) el.style.display = (k === tabKey) ? 'flex' : 'none';
    }

    if (tabKey === 'PROGRAM') this.renderTpCodeView();
    else if (tabKey === 'JOBS') this.renderTpJobsView();
    else if (tabKey === 'POSITIONS') this.renderTpPositionsView();
  }

  renderTpAllViews() {
    const nameEl = document.getElementById('dp-tp-active-name');
    if (nameEl) nameEl.textContent = this.currentTpName;
    this.updateTpRegisterUI();
    this.renderTpCodeView();
    this.renderTpJobsView();
    this.renderTpPositionsView();
  }

  updateTpRegisterUI() {
    const r1 = document.getElementById('dp-reg-1');
    const r2 = document.getElementById('dp-reg-2');
    if (r1) r1.textContent = this.tpRegisters[1] ?? 0;
    if (r2) r2.textContent = this.tpRegisters[2] ?? 0;
  }

  renderTpCodeView() {
    const host = document.getElementById('dp-tp-code-view-host');
    if (!host) return;
    const prog = this.tpPrograms[this.currentTpName];
    if (!prog) return;

    const nameEl = document.getElementById('dp-tp-active-name');
    if (nameEl) nameEl.textContent = this.currentTpName;

    const btnToggleRaw = document.getElementById('dp-tp-btn-toggle-raw');
    if (btnToggleRaw) {
      btnToggleRaw.textContent = this.isTpRawEdit ? '📋 XEM BẢNG' : '✏️ SỬA CODE TỰ DO';
      btnToggleRaw.style.background = this.isTpRawEdit ? '#b45309' : '#1e3a8a';
      btnToggleRaw.style.borderColor = this.isTpRawEdit ? '#facc15' : '#60a5fa';
    }

    const isLive = (this.autoLiveLine >= 0 && this.currentTpName === 'DELTA_AUTO_VISION' && !this.isTpRunning);
    const livePill = document.getElementById('dp-tp-live-pill');
    if (livePill) {
      livePill.style.display = isLive ? 'inline-flex' : 'none';
      if (isLive) livePill.textContent = `● AUTO LIVE${this.autoLiveLabel ? `: ${this.autoLiveLabel}` : ''}`;
    }

    if (this.isTpRawEdit) {
      host.innerHTML = `
        <div class="dp-tp-raw-wrap">
          <textarea class="dp-tp-raw-editor" id="dp-tp-raw-textarea" spellcheck="false">${this.escapeHtml(prog.lines.join('\n'))}</textarea>
          <div class="yp-raw-hint-bar">
            Cú pháp FANUC TP: <b>VISION RUN_FIND 'COGNEX_CHOCO'</b> | <b>VISION GET_OFFSET ... VR[1] JMP,LBL[99]</b> | <b>TRACKING START/END LNTK[1]</b> | <b>L P[2] 2000mm/sec CNT50 VOFFSET,VR[1]</b> | <b>L P[5] Offset,PR[R[1]]</b> | <b>RO[1]=ON/OFF</b> | <b>IF R[1]&gt;=4,R[1]=0</b> | <b>LBL/JMP</b> | <b>END</b>
          </div>
          <div style="display:flex; gap:8px; justify-content:flex-end;">
            <button type="button" class="dp-action-btn" id="dp-tp-btn-raw-cancel">✕ QUAY LẠI BẢNG</button>
            <button type="button" class="dp-action-btn btn-goto" id="dp-tp-btn-raw-save">💾 LƯU &amp; ÁP DỤNG CODE FANUC TP</button>
          </div>
        </div>
      `;
      const btnCancel = document.getElementById('dp-tp-btn-raw-cancel');
      if (btnCancel) btnCancel.addEventListener('click', () => {
        this.isTpRawEdit = false;
        this.renderTpCodeView();
      });
      const btnSave = document.getElementById('dp-tp-btn-raw-save');
      if (btnSave) btnSave.addEventListener('click', () => {
        const ta = document.getElementById('dp-tp-raw-textarea');
        if (ta) {
          const lines = ta.value.split(/\r?\n/).map(l => l.trim()).filter(Boolean);
          prog.lines = lines.length > 0 ? lines : ['! EMPTY TP', 'END'];
          if (this.tpCursorLine >= prog.lines.length) this.tpCursorLine = 0;
          this.isTpRawEdit = false;
          this.saveToLocalStorage();
          this.renderTpCodeView();
          this.setPrompt(`Đã lưu ${prog.lines.length} dòng code FANUC TP vào [${this.currentTpName}]!`, 'success');
        }
      });
      return;
    }

    const rowsHtml = prog.lines.map((line, idx) => {
      const isSel = (idx === this.tpCursorLine);
      const isRun = (this.isTpRunning && idx === this.tpCursorLine);
      const isAuto = (isLive && idx === this.autoLiveLine);
      return `
        <tr class="dp-tp-row ${isSel ? 'selected' : ''} ${isRun ? 'running' : ''} ${isAuto ? 'auto-live' : ''}" data-idx="${idx}">
          <td class="dp-tp-lnum">${idx + 1}:</td>
          <td>${this.formatTpSyntaxHtml(line)}</td>
        </tr>
      `;
    }).join('');

    host.innerHTML = `
      <div class="dp-tp-table-scroll" id="dp-tp-table-scroll">
        <table class="dp-tp-table">
          <thead>
            <tr>
              <th style="width:48px;">DÒNG</th>
              <th>CHƯƠNG TRÌNH FANUC TP (${prog.lines.length} DÒNG — CLICK ĐỂ CHỌN CON TRỎ)</th>
            </tr>
          </thead>
          <tbody>${rowsHtml}</tbody>
        </table>
      </div>
      <div class="yp-raw-hint-bar" style="color:#cbd5e1;">
        ℹ️ <b>${prog.name}:</b> ${this.escapeHtml(prog.desc || '')}
      </div>
    `;

    host.querySelectorAll('.dp-tp-row').forEach(row => {
      row.addEventListener('click', () => {
        this.tpCursorLine = parseInt(row.dataset.idx, 10);
        this.renderTpCodeView();
      });
    });
  }

  renderTpJobsView() {
    const host = document.getElementById('dp-tp-jobs-host');
    if (!host) return;

    const cards = Object.values(this.tpPrograms).map(p => {
      const active = (p.name === this.currentTpName);
      return `
        <div class="yp-proj-card ${active ? 'active-proj' : ''}" style="padding:8px 10px;">
          <div class="yp-proj-card-header">
            <div class="yp-proj-card-name" style="font-size:12.5px;">
              <span>⚡</span>
              <b>${this.escapeHtml(p.name)}</b>
              ${active ? '<span class="yp-badge-active">ĐANG CHỌN</span>' : ''}
            </div>
            <button type="button" class="dp-action-btn ${active ? 'btn-goto' : 'btn-teach'} dp-tp-pick-job" data-tpname="${this.escapeHtml(p.name)}">
              ${active ? '✓ ĐANG MỞ' : '▶ MỞ CHƯƠNG TRÌNH'}
            </button>
          </div>
          <div class="yp-proj-card-desc" style="font-size:11px;">${this.escapeHtml(p.desc || '')} (${p.lines.length} dòng)</div>
        </div>
      `;
    }).join('');

    host.innerHTML = `
      <div style="display:flex; flex-direction:column; gap:6px; max-height:220px; overflow-y:auto;">${cards}</div>
      <div style="background:#0f172a; border:1px solid #1e293b; border-radius:6px; padding:8px; display:flex; flex-direction:column; gap:6px;">
        <span style="font-family:var(--font-mono); font-size:11px; font-weight:800; color:#fed100;">➕ TẠO CHƯƠNG TRÌNH FANUC TP MỚI:</span>
        <div style="display:grid; grid-template-columns:1.2fr 1fr auto; gap:6px; align-items:center;">
          <input type="text" id="dp-tp-new-name" value="MY_DELTA_TP_01" style="background:#060a12; border:1px solid #334155; color:#fed100; font-family:var(--font-mono); font-size:12px; font-weight:800; padding:5px 8px; border-radius:4px;">
          <select id="dp-tp-new-tmpl" style="background:#060a12; border:1px solid #334155; color:#e2e8f0; font-family:var(--font-mono); font-size:11.5px; padding:5px 6px; border-radius:4px;">
            <option value="PICK_PLACE">Mẫu Gắp Thả (P[1..5])</option>
            <option value="VISION_TRACK">Mẫu Vision Tracking</option>
            <option value="SQUARE">Mẫu Vẽ Hình Vuông</option>
            <option value="BLANK">Chương Trình Trống</option>
          </select>
          <button type="button" class="dp-action-btn btn-goto" id="dp-tp-btn-create-job">➕ TẠO &amp; MỞ</button>
        </div>
      </div>
    `;

    host.querySelectorAll('.dp-tp-pick-job').forEach(btn => {
      btn.addEventListener('click', () => {
        this.currentTpName = btn.dataset.tpname;
        this.tpCursorLine = 0;
        this.isTpRawEdit = false;
        this.switchTpTab('PROGRAM');
        this.setPrompt(`Đã mở chương trình FANUC TP [${this.currentTpName}].`, 'info');
      });
    });

    const btnCreate = document.getElementById('dp-tp-btn-create-job');
    if (btnCreate) {
      btnCreate.addEventListener('click', () => {
        const nameInp = document.getElementById('dp-tp-new-name');
        const tmplSel = document.getElementById('dp-tp-new-tmpl');
        const name = (nameInp?.value || 'NEW_DELTA_TP').trim().toUpperCase().replace(/\s+/g, '_');
        const tmpl = tmplSel?.value || 'PICK_PLACE';

        let lines = ['! CHUONG TRINH FANUC TP MOI', 'J P[1:HOME] 80% FINE', 'END'];
        if (tmpl === 'PICK_PLACE') lines = [...this.tpPrograms['DELTA_PICK_PLACE'].lines];
        else if (tmpl === 'VISION_TRACK') lines = [...this.tpPrograms['DELTA_AUTO_VISION'].lines];
        else if (tmpl === 'SQUARE') lines = [...this.tpPrograms['DELTA_SQUARE_DEMO'].lines];

        this.tpPrograms[name] = {
          name,
          desc: `Chương trình người dùng tạo (${tmpl})`,
          lines
        };
        this.currentTpName = name;
        this.tpCursorLine = 0;
        this.isTpRawEdit = false;
        this.saveToLocalStorage();
        this.switchTpTab('PROGRAM');
        this.setPrompt(`Đã tạo chương trình FANUC TP mới [${name}] (${lines.length} dòng).`, 'success');
      });
    }
  }

  saveToLocalStorage() {
    try {
      const payload = {
        positionRegisters: this.positionRegisters,
        tpPrograms: this.tpPrograms
      };
      localStorage.setItem(this.storageKey, JSON.stringify(payload));
    } catch (_) {}
  }

  loadFromLocalStorage() {
    try {
      const raw = localStorage.getItem(this.storageKey);
      if (!raw) return;
      const data = JSON.parse(raw);
      if (Array.isArray(data?.positionRegisters) && data.positionRegisters.length > 0) {
        const valid = data.positionRegisters.filter(p => p && Number.isFinite(p.id) && Number.isFinite(p.x) && Number.isFinite(p.y) && Number.isFinite(p.z));
        if (valid.length > 0) this.positionRegisters = valid;
      }
      if (data?.tpPrograms && typeof data.tpPrograms === 'object') {
        for (const [k, prog] of Object.entries(data.tpPrograms)) {
          if (prog && Array.isArray(prog.lines)) {
            this.tpPrograms[k] = prog;
          }
        }
      }
    } catch (_) {}
  }

  getNextPosRegisterId() {
    let maxId = 0;
    for (const p of this.positionRegisters) {
      if (p.id > maxId) maxId = p.id;
    }
    return maxId + 1;
  }

  addNewPosRegister(fromCurrentPose = false) {
    const newId = this.getNextPosRegisterId();
    let newReg;
    if (fromCurrentPose) {
      newReg = {
        id: newId,
        comment: `USER_P${newId}`,
        x: Number(this.currentPos.x.toFixed(1)),
        y: Number(this.currentPos.y.toFixed(1)),
        z: Number(this.currentPos.z.toFixed(1)),
        w: Number(this.currentYaw.toFixed(1))
      };
    } else {
      const sel = this.positionRegisters.find(p => p.id === this.selectedPosRegId) || this.positionRegisters[0];
      newReg = { ...sel, id: newId, comment: `USER_P${newId}` };
    }
    this.positionRegisters.push(newReg);
    this.selectedPosRegId = newId;
    this.saveToLocalStorage();
    this.renderTpPositionsView();
    this.setPrompt(`[THÊM ĐIỂM P[${newId}]] ${fromCurrentPose ? 'Đã tạo & bắt tọa độ 3D hiện tại' : 'Đã tạo điểm mới'} (${newReg.x}, ${newReg.y}, ${newReg.z} mm, W=${newReg.w}°).`, 'success');
  }

  movePosRegisterOrder(dir) {
    const idx = this.positionRegisters.findIndex(p => p.id === this.selectedPosRegId);
    const targetIdx = idx + dir;
    if (idx === -1 || targetIdx < 0 || targetIdx >= this.positionRegisters.length) return;
    const tmp = this.positionRegisters[idx];
    this.positionRegisters[idx] = this.positionRegisters[targetIdx];
    this.positionRegisters[targetIdx] = tmp;
    this.saveToLocalStorage();
    this.renderTpPositionsView();
    this.setPrompt(`Đã đổi thứ tự hiển thị P[${tmp.id}] (giữ nguyên mã P[${tmp.id}] trong code).`, 'info');
  }

  deleteSelectedPosRegister() {
    if (this.positionRegisters.length <= 1) {
      this.setPrompt('Cần giữ lại ít nhất 1 điểm tọa độ P[n]!', 'warning');
      return;
    }
    const idx = this.positionRegisters.findIndex(p => p.id === this.selectedPosRegId);
    if (idx === -1) return;
    const removed = this.positionRegisters.splice(idx, 1)[0];
    this.selectedPosRegId = this.positionRegisters[Math.min(idx, this.positionRegisters.length - 1)].id;
    this.saveToLocalStorage();
    this.renderTpPositionsView();
    this.setPrompt(`Đã xóa điểm P[${removed.id}] (${removed.comment}).`, 'info');
  }

  insertMoveToSelectedPosReg(moveType = 'L') {
    const reg = this.positionRegisters.find(p => p.id === this.selectedPosRegId);
    const prog = this.tpPrograms[this.currentTpName];
    if (!reg || !prog) return;
    const cmd = (moveType === 'J')
      ? `J P[${reg.id}:${reg.comment}] 80% FINE`
      : `L P[${reg.id}:${reg.comment}] 1200mm/sec FINE`;
    const endIdx = prog.lines.findIndex(l => l.trim().toUpperCase() === 'END');
    if (endIdx !== -1) {
      prog.lines.splice(endIdx, 0, cmd);
    } else {
      prog.lines.push(cmd);
    }
    this.saveToLocalStorage();
    this.setPrompt(`[CHÈN VÀO ${this.currentTpName}] Đã thêm "${cmd}" (qua tab CODE FANUC TP để xem & chạy).`, 'success');
  }

  renderTpPositionsView() {
    const host = document.getElementById('dp-tp-positions-host');
    if (!host) return;

    const tabBtn = document.getElementById('dp-tp-tab-pos-btn');
    if (tabBtn) tabBtn.textContent = `📍 3. TỌA ĐỘ P[1..${this.positionRegisters.length}]`;

    const selIdx = Math.max(0, this.positionRegisters.findIndex(p => p.id === this.selectedPosRegId));
    const selReg = this.positionRegisters[selIdx] || this.positionRegisters[0];
    this.selectedPosRegId = selReg.id;

    const rows = this.positionRegisters.map(p => {
      const sel = (p.id === this.selectedPosRegId);
      return `
        <tr class="dp-tp-row ${sel ? 'selected' : ''}" data-pid="${p.id}">
          <td class="dp-tp-lnum">P[${p.id}]</td>
          <td style="color:#facc15; font-weight:700;">${this.escapeHtml(p.comment)}</td>
          <td>${p.x.toFixed(1)}</td>
          <td>${p.y.toFixed(1)}</td>
          <td>${p.z.toFixed(1)}</td>
          <td>${p.w.toFixed(1)}°</td>
        </tr>
      `;
    }).join('');

    const optionsHtml = this.positionRegisters.map(p =>
      `<option value="${p.id}" ${p.id === this.selectedPosRegId ? 'selected' : ''}>P[${p.id}] — ${this.escapeHtml(p.comment)}</option>`
    ).join('');

    host.innerHTML = `
      <div class="dp-tp-pos-table-scroll">
        <table class="dp-tp-table" style="font-size:12px;">
          <thead>
            <tr>
              <th>ĐIỂM</th>
              <th>GHI CHÚ</th>
              <th>X (mm)</th>
              <th>Y (mm)</th>
              <th>Z (mm)</th>
              <th>W (Yaw)</th>
            </tr>
          </thead>
          <tbody>${rows}</tbody>
        </table>
      </div>

      <div class="yp-var-selector-bar">
        <div class="yp-var-selector-row">
          <button type="button" class="yp-var-mini-btn" id="dp-preg-prev" title="Điểm trước">◀</button>
          <select class="yp-var-select" id="dp-preg-select" title="Chọn điểm P[n] cần lưu/sửa">${optionsHtml}</select>
          <button type="button" class="yp-var-mini-btn" id="dp-preg-next" title="Điểm kế tiếp">▶</button>
        </div>
        <div class="yp-var-btn-row">
          <button type="button" class="yp-var-mini-btn btn-add" id="dp-preg-add">➕ THÊM P[MỚI]</button>
          <button type="button" class="yp-var-mini-btn btn-add" id="dp-preg-add-3d" title="Tạo điểm P mới và bắt ngay tọa độ 3D hiện tại">⚡ TẠO P[MỚI] TỪ 3D</button>
          <button type="button" class="yp-var-mini-btn" id="dp-preg-up">▲ LÊN</button>
          <button type="button" class="yp-var-mini-btn" id="dp-preg-down">▼ XUỐNG</button>
          <button type="button" class="yp-var-mini-btn btn-del" id="dp-preg-del">🗑️ XÓA</button>
        </div>
      </div>

      <div class="yp-var-storage-note">
        Đích lưu hiện tại: <b>P[${selReg.id}:${this.escapeHtml(selReg.comment)}]</b> — tự lưu vào Position Register &amp; trình duyệt. Dùng <b>J/L P[${selReg.id}]</b> trong chương trình <b>${this.currentTpName}</b>.
      </div>

      <div class="dp-tp-pos-edit-grid">
        <label>Tên P[${selReg.id}]<input type="text" id="dp-preg-comment" value="${this.escapeHtml(selReg.comment)}"></label>
        <label>X (mm)<input type="number" step="5" id="dp-preg-x" value="${selReg.x}"></label>
        <label>Y (mm)<input type="number" step="5" id="dp-preg-y" value="${selReg.y}"></label>
        <label>Z (mm)<input type="number" step="2" id="dp-preg-z" value="${selReg.z}"></label>
        <label>W Yaw (°)<input type="number" step="5" id="dp-preg-w" value="${selReg.w}"></label>
      </div>

      <div class="dp-tp-actions" style="justify-content:space-between;">
        <button type="button" class="dp-action-btn btn-teach" id="dp-preg-btn-teach">📸 TEACH 3D VÀO P[${selReg.id}]</button>
        <div class="dp-tp-actions">
          <button type="button" class="dp-action-btn" id="dp-preg-btn-save" style="background:#0369a1; border-color:#38bdf8;">💾 LƯU SỐ VÀO P[${selReg.id}]</button>
          <button type="button" class="dp-action-btn btn-goto" id="dp-preg-btn-move">▶ MOVE TO P[${selReg.id}]</button>
        </div>
      </div>

      <div style="display:grid; grid-template-columns:1fr 1fr; gap:6px;">
        <button type="button" class="dp-action-btn" id="dp-preg-ins-j" style="background:#0f3a5c; border-color:#38bdf8;">➕ CHÈN J P[${selReg.id}] VÀO CODE</button>
        <button type="button" class="dp-action-btn" id="dp-preg-ins-l" style="background:#0f3a5c; border-color:#38bdf8;">➕ CHÈN L P[${selReg.id}] VÀO CODE</button>
      </div>
    `;

    host.querySelectorAll('.dp-tp-row').forEach(tr => {
      tr.addEventListener('click', () => {
        this.selectedPosRegId = parseInt(tr.dataset.pid, 10);
        this.renderTpPositionsView();
      });
    });

    const selEl = document.getElementById('dp-preg-select');
    if (selEl) selEl.addEventListener('change', () => {
      this.selectedPosRegId = parseInt(selEl.value, 10) || this.positionRegisters[0].id;
      this.renderTpPositionsView();
    });

    const btnPrev = document.getElementById('dp-preg-prev');
    if (btnPrev) btnPrev.addEventListener('click', () => {
      const nextIdx = (selIdx - 1 + this.positionRegisters.length) % this.positionRegisters.length;
      this.selectedPosRegId = this.positionRegisters[nextIdx].id;
      this.renderTpPositionsView();
    });

    const btnNext = document.getElementById('dp-preg-next');
    if (btnNext) btnNext.addEventListener('click', () => {
      const nextIdx = (selIdx + 1) % this.positionRegisters.length;
      this.selectedPosRegId = this.positionRegisters[nextIdx].id;
      this.renderTpPositionsView();
    });

    const btnAdd = document.getElementById('dp-preg-add');
    if (btnAdd) btnAdd.addEventListener('click', () => this.addNewPosRegister(false));

    const btnAdd3d = document.getElementById('dp-preg-add-3d');
    if (btnAdd3d) btnAdd3d.addEventListener('click', () => this.addNewPosRegister(true));

    const btnUp = document.getElementById('dp-preg-up');
    if (btnUp) btnUp.addEventListener('click', () => this.movePosRegisterOrder(-1));

    const btnDown = document.getElementById('dp-preg-down');
    if (btnDown) btnDown.addEventListener('click', () => this.movePosRegisterOrder(1));

    const btnDel = document.getElementById('dp-preg-del');
    if (btnDel) btnDel.addEventListener('click', () => this.deleteSelectedPosRegister());

    const btnInsJ = document.getElementById('dp-preg-ins-j');
    if (btnInsJ) btnInsJ.addEventListener('click', () => this.insertMoveToSelectedPosReg('J'));

    const btnInsL = document.getElementById('dp-preg-ins-l');
    if (btnInsL) btnInsL.addEventListener('click', () => this.insertMoveToSelectedPosReg('L'));

    const btnTeach = document.getElementById('dp-preg-btn-teach');
    if (btnTeach) {
      btnTeach.addEventListener('click', () => {
        selReg.x = Number(this.currentPos.x.toFixed(1));
        selReg.y = Number(this.currentPos.y.toFixed(1));
        selReg.z = Number(this.currentPos.z.toFixed(1));
        selReg.w = Number(this.currentYaw.toFixed(1));
        this.syncRegistersToPointMemory();
        this.saveToLocalStorage();
        this.renderTpPositionsView();
        this.setPrompt(`[TEACH P[${selReg.id}]] Đã bắt tọa độ 3D (${selReg.x}, ${selReg.y}, ${selReg.z} mm, Yaw=${selReg.w}°).`, 'success');
      });
    }

    const btnSave = document.getElementById('dp-preg-btn-save');
    if (btnSave) {
      btnSave.addEventListener('click', () => {
        const cmt = (document.getElementById('dp-preg-comment')?.value || selReg.comment).trim().toUpperCase().slice(0, 14);
        const nx = parseFloat(document.getElementById('dp-preg-x')?.value);
        const ny = parseFloat(document.getElementById('dp-preg-y')?.value);
        const nz = parseFloat(document.getElementById('dp-preg-z')?.value);
        const nw = parseFloat(document.getElementById('dp-preg-w')?.value) || 0;
        const ws = this.kinematics.checkWorkspace(nx, ny, nz);
        if (!ws.valid) {
          this.setPrompt(`[NGOÀI VÙNG LÀM VIỆC DELTA]: ${ws.reason}`, 'danger');
          return;
        }
        selReg.comment = cmt || selReg.comment;
        selReg.x = Number(nx.toFixed(1));
        selReg.y = Number(ny.toFixed(1));
        selReg.z = Number(nz.toFixed(1));
        selReg.w = Number(nw.toFixed(1));
        this.syncRegistersToPointMemory();
        this.saveToLocalStorage();
        this.renderTpPositionsView();
        this.setPrompt(`[ĐÃ LƯU VÀO P[${selReg.id}:${selReg.comment}]] (${selReg.x}, ${selReg.y}, ${selReg.z} mm, W=${selReg.w}°).`, 'success');
      });
    }

    const btnMove = document.getElementById('dp-preg-btn-move');
    if (btnMove) {
      btnMove.addEventListener('click', async () => {
        if (this.isTpRunning || this.isAutoRunning) return;
        const ws = this.kinematics.checkWorkspace(selReg.x, selReg.y, selReg.z);
        if (!ws.valid) {
          this.setPrompt(`[NGOÀI VÙNG]: ${ws.reason}`, 'danger');
          return;
        }
        this.tpAborted = false;
        this.setPrompt(`Đang di chuyển Delta tới P[${selReg.id}:${selReg.comment}]...`, 'info');
        await this.interpolateMoveWithYaw(selReg.x, selReg.y, selReg.z, selReg.w, 0.45);
        this.setPrompt(`Đã tới P[${selReg.id}:${selReg.comment}].`, 'success');
      });
    }
  }

  /**
   * Executes a single FANUC TP instruction line on the 3D Delta Robot
   */
  async parseAndExecuteFanucTPLine(rawLine) {
    const rawTrim = (rawLine || '').trim();
    if (!rawTrim || rawTrim.startsWith('!') || rawTrim.startsWith('//')) return { ok: true };
    const line = rawTrim.replace(/;\s*!.*$/, '').trim();
    if (!line || line.startsWith('!') || line.startsWith('//')) return { ok: true };
    if (/^END$/i.test(line)) return { ok: true, ended: true };
    if (/^LBL\[\s*\d+\s*\]$/i.test(line)) return { ok: true };
    if (/^UFRAME_NUM\s*=|^UTOOL_NUM\s*=/i.test(line)) return { ok: true };

    const sleep = (ms) => new Promise(r => setTimeout(r, ms));
    const evalCond = (rVal, op, cmp) => {
      if (op === '<') return rVal < cmp;
      if (op === '<=') return rVal <= cmp;
      if (op === '>') return rVal > cmp;
      if (op === '>=') return rVal >= cmp;
      if (op === '=' || op === '==') return rVal === cmp;
      if (op === '<>') return rVal !== cmp;
      return false;
    };

    // 1. JMP LBL[n]
    let m = line.match(/^JMP\s+LBL\[(\d+)\]/i);
    if (m) {
      return { ok: true, jumpLabel: parseInt(m[1], 10) };
    }

    // 2. IF R[n] <op> <val>, JMP LBL[m]
    m = line.match(/^IF\s+R\[(\d+)\]\s*(<=|>=|<>|==|=|<|>)\s*(-?\d+(?:\.\d+)?)\s*,\s*JMP\s+LBL\[(\d+)\]/i);
    if (m) {
      const rVal = Number(this.tpRegisters[parseInt(m[1], 10)] || 0);
      return evalCond(rVal, m[2], parseFloat(m[3]))
        ? { ok: true, jumpLabel: parseInt(m[4], 10) }
        : { ok: true };
    }

    // 2b. IF R[n] <op> <val>, R[m] = <val2>
    m = line.match(/^IF\s+R\[(\d+)\]\s*(<=|>=|<>|==|=|<|>)\s*(-?\d+(?:\.\d+)?)\s*,\s*R\[(\d+)\]\s*=\s*(-?\d+(?:\.\d+)?)/i);
    if (m) {
      const rVal = Number(this.tpRegisters[parseInt(m[1], 10)] || 0);
      if (evalCond(rVal, m[2], parseFloat(m[3]))) {
        this.tpRegisters[parseInt(m[4], 10)] = parseFloat(m[5]);
        this.updateTpRegisterUI();
      }
      return { ok: true };
    }

    // 3. R[n] = R[m] (+/-) k  or  R[n] = k
    m = line.match(/^R\[(\d+)\]\s*=\s*R\[(\d+)\]\s*([+-])\s*(-?\d+(?:\.\d+)?)/i);
    if (m) {
      const dst = parseInt(m[1], 10);
      const srcVal = Number(this.tpRegisters[parseInt(m[2], 10)] || 0);
      const delta = parseFloat(m[4]);
      this.tpRegisters[dst] = m[3] === '+' ? srcVal + delta : srcVal - delta;
      this.updateTpRegisterUI();
      return { ok: true };
    }
    m = line.match(/^R\[(\d+)\]\s*=\s*(-?\d+(?:\.\d+)?)/i);
    if (m) {
      this.tpRegisters[parseInt(m[1], 10)] = parseFloat(m[2]);
      this.updateTpRegisterUI();
      return { ok: true };
    }

    // 4. RO[1]=ON/OFF or DO[1]=ON/OFF (Vacuum Gripper)
    m = line.match(/^(?:RO|DO)\[(\d+)\]\s*=\s*(ON|OFF)/i);
    if (m) {
      const ch = parseInt(m[1], 10);
      const on = (m[2].toUpperCase() === 'ON');
      if (ch === 1) {
        this.toggleVacuum(on);
      }
      return { ok: true };
    }

    // 4b. VISION RUN_FIND '...'
    if (/^VISION\s+RUN_FIND\b/i.test(line)) {
      const queue = this.app?.physicsEngine?.visionQueue || [];
      let chosenEntry = queue.find(q => q?.mesh?.parent && q.mesh.position.x >= 0.85 && q.mesh.position.x <= 2.9);
      let bar = chosenEntry?.mesh || this.findClosestCandyBarForDelta(0.45);
      if (!bar && this.app?.factory?.spawnProduct) {
        bar = this.app.factory.spawnProduct(1.25, (Math.random() - 0.5) * 0.08, (Math.random() - 0.5) * 30);
        await sleep(20);
      }
      if (!bar) {
        this.vr1 = { valid: false, isNG: true, x_mm: 0, z_mm: 0, yawDeg: 0, basePulse: 0, scanX0: 2.8, mesh: null };
        this.updateVisionTrackingTelemetry();
        this.setPrompt('[iRVision] Không tìm thấy thanh kẹo OK trong vùng quét.', 'warning');
        return { ok: true };
      }

      const wp = new THREE.Vector3();
      bar.getWorldPosition(wp);
      const base = this.deltaRobot?.basePosition || new THREE.Vector3(1.2, 1.42, -0.1);
      const itemMeta = this.app?.factory?.infeedProducts?.find(p => p.mesh === bar);
      const yawDeg = THREE.MathUtils.radToDeg(bar.rotation?.y || 0);
      this.vr1 = {
        valid: true,
        isNG: false,
        x_mm: Number(((wp.x - base.x) * 1000.0).toFixed(1)),
        z_mm: Number(((wp.z - base.z) * 1000.0).toFixed(1)),
        yawDeg: Number(yawDeg.toFixed(1)),
        basePulse: Math.floor(chosenEntry?.baseEncoderPulse ?? itemMeta?.baseEncoderPulse ?? this.app?.factory?.encoderPulseCounter ?? 0),
        scanX0: chosenEntry?.x ?? itemMeta?.scanX0 ?? wp.x,
        mesh: bar
      };
      this.updateVisionTrackingTelemetry();
      this.setPrompt(`[iRVision] Tìm thấy phôi OK: VR[1] = (X=${this.vr1.x_mm}mm, Z=${this.vr1.z_mm}mm, θ=${this.vr1.yawDeg}°)`, 'info');
      return { ok: true };
    }

    // 4c. VISION GET_OFFSET '...' VR[1] [JMP,LBL[99]]
    m = line.match(/^VISION\s+GET_OFFSET\s+.*?VR\[(\d+)\](?:\s+JMP\s*,\s*LBL\[(\d+)\])?/i);
    if (m) {
      const failLbl = m[2] ? parseInt(m[2], 10) : undefined;
      if (!this.vr1?.valid || this.vr1.isNG || !this.vr1.mesh?.parent) {
        this.updateVisionTrackingTelemetry();
        if (failLbl !== undefined) {
          this.setPrompt(`[VR[1] NG/TRỐNG] Nhảy tới LBL[${failLbl}] để bỏ qua/loại phế phẩm!`, 'warning');
          return { ok: true, jumpLabel: failLbl };
        }
        return { ok: true };
      }
      const itemMeta = this.app?.factory?.infeedProducts?.find(p => p.mesh === this.vr1.mesh);
      if (itemMeta?.baseEncoderPulse !== undefined) {
        this.vr1.basePulse = Math.floor(itemMeta.baseEncoderPulse);
      }
      this.updateVisionTrackingTelemetry();
      this.setPrompt(`[VR[1] LATCH] Đã khóa offset Vision + Base Encoder Pulse=${this.vr1.basePulse}`, 'info');
      return { ok: true };
    }

    // 4d. TRACKING START LNTK[1]
    if (/^TRACKING\s+START\b/i.test(line)) {
      if (!this.vr1?.mesh?.parent) {
        const bar = this.findClosestCandyBarForDelta(0.45);
        if (bar) {
          const wp = new THREE.Vector3();
          bar.getWorldPosition(wp);
          const base = this.deltaRobot?.basePosition || new THREE.Vector3(1.2, 1.42, -0.1);
          this.vr1 = {
            valid: true,
            isNG: false,
            x_mm: Number(((wp.x - base.x) * 1000.0).toFixed(1)),
            z_mm: Number(((wp.z - base.z) * 1000.0).toFixed(1)),
            yawDeg: Number(THREE.MathUtils.radToDeg(bar.rotation?.y || 0).toFixed(1)),
            basePulse: Math.floor(this.app?.factory?.encoderPulseCounter ?? 0),
            scanX0: wp.x,
            mesh: bar
          };
        }
      }
      this.trackingActive = true;
      this.updateVisionTrackingTelemetry();
      this.setPrompt('[LNTK[1]] Bắt đầu bám băng tải động theo xung Encoder (X(t)=X0−ΔP×0.1mm)!', 'success');
      return { ok: true };
    }

    // 4e. TRACKING END LNTK[1]
    if (/^TRACKING\s+END\b/i.test(line)) {
      this.trackingActive = false;
      this.updateVisionTrackingTelemetry();
      await this.interpolateMoveWithYaw(this.currentPos.x, this.currentPos.y, -355.0, 0.0, 0.18);
      this.setPrompt('[LNTK[1] END] Đã thoát khung bám băng tải & nắn góc Yaw → 0°!', 'info');
      return { ok: true };
    }

    // 5. WAIT DI[10]=ON (Wait for Vision/Infeed Candy Bar)
    if (/^WAIT\s+DI\[\d+\]\s*=\s*ON/i.test(line)) {
      this.setPrompt('[FANUC TP] Đang chờ cảm biến Vision DI[10]=ON phát hiện thanh kẹo OK...', 'info');
      let waited = 0;
      while (!this.tpAborted && waited < 2500) {
        const bar = this.findClosestCandyBarForDelta(0.45);
        if (bar) break;
        await sleep(80);
        waited += 80;
      }
      return { ok: true };
    }

    // 6. WAIT <sec>(sec)
    m = line.match(/^WAIT\s+(\d+(?:\.\d+)?)(?:\s*\(\s*sec\s*\))?/i);
    if (m) {
      const ms = Math.max(20, Math.min(5000, parseFloat(m[1]) * 1000));
      await sleep(ms);
      return { ok: true };
    }

    // 7. TRACK_PICK DI[10] <spd>mm/sec ... (Dynamic Conveyor Tracking Pick)
    if (/^TRACK_PICK\b/i.test(line)) {
      let bar = this.findClosestCandyBarForDelta(0.40);
      if (!bar && this.app?.factory?.spawnProduct) {
        bar = this.app.factory.spawnProduct(1.25, (Math.random() - 0.5) * 0.08, 12);
        await sleep(20);
      }
      if (!bar) {
        this.setPrompt('[TRACK_PICK] Không tìm thấy thanh kẹo OK trong tầm gắp!', 'warning');
        return { ok: true };
      }

      const base = this.deltaRobot?.basePosition || new THREE.Vector3(1.2, 1.42, -0.1);
      const tipOff = this.deltaRobot?.tipOffset ?? 0.109;
      const wp = new THREE.Vector3();
      const totalSteps = 14;
      const startX = this.currentPos.x;
      const startY = this.currentPos.y;
      const startZ = this.currentPos.z;
      const startYaw = this.currentYaw;

      for (let i = 1; i <= totalSteps; i++) {
        if (this.tpAborted) return { ok: true };
        bar.getWorldPosition(wp);
        let lx = (wp.x - base.x) * 1000.0;
        let ly = (wp.z - base.z) * 1000.0;
        const rad = Math.hypot(lx, ly);
        if (rad > 240.0) {
          const scale = 240.0 / rad;
          lx *= scale;
          ly *= scale;
        }
        const lz = THREE.MathUtils.clamp((wp.y + 0.025 + tipOff - base.y) * 1000.0, -435.0, -395.0);
        const targetYaw = THREE.MathUtils.radToDeg(bar.rotation?.y || 0);

        const u = i / totalSteps;
        const ease = u * u * u * (10.0 - 15.0 * u + 6.0 * u * u);
        this.updateKinematicsPose(
          startX + (lx - startX) * ease,
          startY + (ly - startY) * ease,
          startZ + (lz - startZ) * ease,
          startYaw + (targetYaw - startYaw) * ease
        );
        this.updateLiveDisplay();
        await sleep(16);
      }
      return { ok: true };
    }

    // 8. J P[n...] <pct>% ...  or  L P[n...] <spd>mm/sec ... (with optional VOFFSET,VR[1] / Offset,PR[R[1]])
    m = line.match(/^(J|L)\s+P\[(\d+)(?::[^\]]*)?\](?:\s+(\d+(?:\.\d+)?)\s*(%|mm\/sec))?/i);
    if (m) {
      const moveType = m[1].toUpperCase();
      const pid = parseInt(m[2], 10);
      const spdVal = m[3] ? parseFloat(m[3]) : (moveType === 'J' ? 80 : 1200);
      const reg = this.positionRegisters.find(p => p.id === pid);
      if (!reg) {
        throw new Error(`Không tồn tại điểm P[${pid}]!`);
      }

      // 8a. Dynamic iRVision + Encoder tracking move: VOFFSET,VR[n]
      if (/\bVOFFSET\s*,\s*VR\[\d+\]/i.test(line) && this.vr1?.mesh?.parent) {
        const bar = this.vr1.mesh;
        const base = this.deltaRobot?.basePosition || new THREE.Vector3(1.2, 1.42, -0.1);
        const tipOff = this.deltaRobot?.tipOffset ?? 0.109;
        const wp = new THREE.Vector3();
        const totalSteps = 14;
        const startX = this.currentPos.x;
        const startY = this.currentPos.y;
        const startZ = this.currentPos.z;
        const startYaw = this.currentYaw;
        const isApproachHeight = (reg.z > -385.0);

        for (let i = 1; i <= totalSteps; i++) {
          if (this.tpAborted) return { ok: true };
          bar.getWorldPosition(wp);
          let lx = (wp.x - base.x) * 1000.0;
          let ly = (wp.z - base.z) * 1000.0;
          const rad = Math.hypot(lx, ly);
          if (rad > 240.0) {
            const scale = 240.0 / rad;
            lx *= scale;
            ly *= scale;
          }
          const lz = isApproachHeight
            ? reg.z
            : THREE.MathUtils.clamp((wp.y + 0.025 + tipOff - base.y) * 1000.0, -435.0, -395.0);
          const targetYaw = THREE.MathUtils.radToDeg(bar.rotation?.y || 0);

          this.vr1.x_mm = Number(lx.toFixed(1));
          this.vr1.z_mm = Number(ly.toFixed(1));
          this.vr1.yawDeg = Number(targetYaw.toFixed(1));

          const u = i / totalSteps;
          const ease = u * u * u * (10.0 - 15.0 * u + 6.0 * u * u);
          this.updateKinematicsPose(
            startX + (lx - startX) * ease,
            startY + (ly - startY) * ease,
            startZ + (lz - startZ) * ease,
            startYaw + (targetYaw - startYaw) * ease
          );
          this.updateLiveDisplay();
          await sleep(16);
        }
        return { ok: true };
      }

      // 8b. Progressive 4-pack slot offset: Offset,PR[R[1]]
      let targetX = reg.x;
      let targetY = reg.y;
      let targetZ = reg.z;
      let targetW = reg.w;
      const prMatch = line.match(/\bOffset\s*,\s*PR\[R\[(\d+)\]\]/i);
      if (prMatch) {
        const regIdx = parseInt(prMatch[1], 10);
        const slot = Math.abs(Math.floor(this.tpRegisters[regIdx] || 0)) % 4;
        targetY = reg.y + (slot - 1.5) * 28.0;
        const rad = Math.hypot(targetX, targetY);
        if (rad > 245.0) {
          const s = 245.0 / rad;
          targetX *= s;
          targetY *= s;
        }
        targetW = 0.0;
      }

      const ws = this.kinematics.checkWorkspace(targetX, targetY, targetZ);
      if (!ws.valid) {
        throw new Error(`Điểm P[${pid}] ngoài vùng làm việc: ${ws.reason}`);
      }

      const distMm = Math.hypot(
        targetX - this.currentPos.x,
        targetY - this.currentPos.y,
        targetZ - this.currentPos.z
      );
      let dur = 0.25;
      if (moveType === 'J') {
        dur = Math.max(0.16, Math.min(1.6, (100.0 / Math.max(10, spdVal)) * 0.35));
      } else {
        dur = Math.max(0.14, Math.min(2.0, distMm / Math.max(150, spdVal)));
      }
      await this.interpolateMoveWithYaw(targetX, targetY, targetZ, targetW, dur);
      return { ok: true };
    }

    return { ok: true };
  }

  async runTpProgram({ loop = false } = {}) {
    if (this.isTpRunning || this.isAutoRunning) return;
    if (this.app?.autoDemoMode) {
      this.app.pauseAutoDemoFromTeach?.();
    }
    this.setAutoLiveTrace(-1);
    this.app?.collisionEngine?.resetAlarm('delta');
    if (this.app?.robotCollisions) this.app.robotCollisions.delta = false;

    const prog = this.tpPrograms[this.currentTpName];
    if (!prog || !prog.lines.length) return;

    this.isTpRunning = true;
    this.isTpLooping = Boolean(loop);
    this.tpAborted = false;
    this.isTpRawEdit = false;

    const pill = document.getElementById('dp-header-status-pill');
    if (pill) {
      pill.textContent = loop ? 'TP LOOP RUN' : 'TP RUNNING';
      pill.className = 'dp-status-pill running';
    }

    this.setPrompt(`[FANUC TP] Đang chạy [${this.currentTpName}] (${loop ? 'LẶP LIÊN TỤC' : '1 LẦN'})...`, 'success');

    try {
      let guardCount = 0;
      while (!this.tpAborted) {
        if (this.tpCursorLine < 0 || this.tpCursorLine >= prog.lines.length) {
          this.tpCursorLine = 0;
        }
        this.renderTpCodeView();
        const activeRow = document.querySelector('#dp-tp-table-scroll .dp-tp-row.running');
        if (activeRow) activeRow.scrollIntoView({ block: 'nearest' });

        const res = await this.parseAndExecuteFanucTPLine(prog.lines[this.tpCursorLine]);
        if (this.tpAborted) break;

        if (res && res.jumpLabel !== undefined) {
          const targetIdx = prog.lines.findIndex(l => new RegExp(`^LBL\\[\\s*${res.jumpLabel}\\s*\\](?:\\s*;.*)?$`, 'i').test(l.trim()));
          if (targetIdx !== -1) {
            // If single-run mode hits backward JMP to loop start without IF condition, only loop when loop=true
            if (!this.isTpLooping && targetIdx <= this.tpCursorLine && !/^IF\s+/i.test(prog.lines[this.tpCursorLine])) {
              this.tpCursorLine++;
            } else {
              this.tpCursorLine = targetIdx;
            }
            await new Promise(r => setTimeout(r, 15));
            guardCount++;
            if (guardCount > 5000) break;
            continue;
          }
        }

        if (res && res.ended) {
          if (this.isTpLooping) {
            this.tpCursorLine = 0;
            await new Promise(r => setTimeout(r, 40));
            continue;
          }
          break;
        }

        this.tpCursorLine++;
        if (this.tpCursorLine >= prog.lines.length) {
          if (this.isTpLooping) {
            this.tpCursorLine = 0;
          } else {
            break;
          }
        }
        await new Promise(r => setTimeout(r, 20));
      }

      if (!this.tpAborted) {
        this.setPrompt(`[HOÀN TẤT] Chương trình FANUC TP [${this.currentTpName}] đã chạy xong!`, 'success');
      }
    } catch (err) {
      this.setPrompt(`[LỖI FANUC TP]: ${err.message}`, 'danger');
    } finally {
      this.isTpRunning = false;
      this.isTpLooping = false;
      this.tpCursorLine = 0;
      if (pill) {
        pill.textContent = 'STANDBY';
        pill.className = 'dp-status-pill';
      }
      this.renderTpCodeView();
    }
  }

  async stepTpForward() {
    if (this.isTpRunning || this.isAutoRunning) return;
    const prog = this.tpPrograms[this.currentTpName];
    if (!prog || !prog.lines.length) return;
    if (this.tpCursorLine >= prog.lines.length) this.tpCursorLine = 0;

    this.tpAborted = false;
    this.isTpRunning = true;
    this.renderTpCodeView();

    try {
      const line = prog.lines[this.tpCursorLine];
      this.setPrompt(`[STEP DÒNG ${this.tpCursorLine + 1}]: ${line}`, 'info');
      const res = await this.parseAndExecuteFanucTPLine(line);
      if (res && res.jumpLabel !== undefined) {
        const targetIdx = prog.lines.findIndex(l => new RegExp(`^LBL\\[\\s*${res.jumpLabel}\\s*\\](?:\\s*;.*)?$`, 'i').test(l.trim()));
        this.tpCursorLine = (targetIdx !== -1) ? targetIdx : (this.tpCursorLine + 1) % prog.lines.length;
      } else {
        this.tpCursorLine = (this.tpCursorLine + 1) % prog.lines.length;
      }
    } catch (err) {
      this.setPrompt(`[LỖI STEP]: ${err.message}`, 'danger');
    } finally {
      this.isTpRunning = false;
      this.renderTpCodeView();
    }
  }

  stopTpProgram() {
    this.tpAborted = true;
    this.isTpRunning = false;
    this.isTpLooping = false;
    this.toggleVacuum(false);
    const pill = document.getElementById('dp-header-status-pill');
    if (pill) {
      pill.textContent = 'STANDBY';
      pill.className = 'dp-status-pill';
    }
    this.renderTpCodeView();
    this.setPrompt('Đã DỪNG thực thi chương trình FANUC TP.', 'warning');
  }

  /**
   * Highlights the live executing line of DELTA_AUTO_VISION during AUTO DEMO mode
   */
  setAutoLiveTrace(lineIdx, stageLabel = '', liveMeta = null) {
    this.autoLiveLine = (typeof lineIdx === 'number') ? lineIdx : -1;
    this.autoLiveLabel = stageLabel || '';

    if (liveMeta && typeof liveMeta === 'object') {
      if (liveMeta.vr1) this.vr1 = { ...this.vr1, ...liveMeta.vr1 };
      if (typeof liveMeta.trackingActive === 'boolean') this.trackingActive = liveMeta.trackingActive;
      if (typeof liveMeta.r1 === 'number') {
        this.tpRegisters[1] = liveMeta.r1;
        this.updateTpRegisterUI();
      }
      this.updateVisionTrackingTelemetry();
    }

    if (this.isTpRunning || this.isAutoRunning || this.isTpRawEdit) return;

    if (this.autoLiveLine >= 0 && this.currentTpName !== 'DELTA_AUTO_VISION') {
      this.currentTpName = 'DELTA_AUTO_VISION';
      this.renderTpCodeView();
      return;
    }

    const scrollBox = document.getElementById('dp-tp-table-scroll');
    if (!scrollBox) return;
    scrollBox.querySelectorAll('.dp-tp-row').forEach(row => {
      const idx = parseInt(row.dataset.idx, 10);
      const active = (this.autoLiveLine >= 0 && idx === this.autoLiveLine);
      row.classList.toggle('auto-live', active);
      if (active) {
        row.scrollIntoView({ block: 'nearest' });
      }
    });

    const livePill = document.getElementById('dp-tp-live-pill');
    if (livePill) {
      if (this.autoLiveLine >= 0) {
        livePill.style.display = 'inline-flex';
        livePill.textContent = `● AUTO LIVE${this.autoLiveLabel ? `: ${this.autoLiveLabel}` : ''}`;
      } else {
        livePill.style.display = 'none';
      }
    }
  }

  /**
   * Updates the real-time FANUC iRVision VR[1] & Encoder LNTK[1] telemetry bar
   */
  updateVisionTrackingTelemetry() {
    const factory = this.app?.factory;
    const queue = this.app?.physicsEngine?.visionQueue || [];
    const base = this.deltaRobot?.basePosition || new THREE.Vector3(1.2, 1.42, -0.1);

    const badgeEl = document.getElementById('dp-vt-badge');
    const vrxEl = document.getElementById('dp-vt-vrx');
    const vrzEl = document.getElementById('dp-vt-vrz');
    const vryEl = document.getElementById('dp-vt-vryaw');
    const qEl = document.getElementById('dp-vt-queue');
    const ngEl = document.getElementById('dp-vt-ng');
    const pEl = document.getElementById('dp-vt-pulse');
    const dpEl = document.getElementById('dp-vt-dpulse');
    const spdEl = document.getElementById('dp-vt-speed');
    if (!badgeEl) return;

    const curPulse = Math.floor(factory?.encoderPulseCounter || 0);
    const activeHead = (this.vr1?.mesh?.parent) ? this.vr1 : (queue[0]?.mesh?.parent ? queue[0] : null);
    let dispX = this.vr1?.x_mm || 0;
    let dispZ = this.vr1?.z_mm || 0;
    let dispYaw = this.vr1?.yawDeg || 0;
    let basePulse = this.vr1?.basePulse ?? Math.floor(factory?.baseEncoderPulse || 0);

    if (activeHead && activeHead.mesh) {
      const wp = new THREE.Vector3();
      activeHead.mesh.getWorldPosition(wp);
      dispX = (wp.x - base.x) * 1000.0;
      dispZ = (wp.z - base.z) * 1000.0;
      dispYaw = THREE.MathUtils.radToDeg(activeHead.mesh.rotation?.y || 0);
      basePulse = activeHead.basePulse ?? activeHead.baseEncoderPulse ?? basePulse;
    }

    const dPulse = Math.max(0, curPulse - (basePulse || curPulse));
    const beltSpeedMmS = factory?.conveyor1Active
      ? Math.round((factory.speedConveyor1 || 0.28) * (factory.infeedRateMultiplier || 1.0) * 1000)
      : 0;

    if (this.trackingActive) {
      badgeEl.className = 'dp-vt-badge is-tracking';
      badgeEl.textContent = 'TRACKING LNTK[1]';
    } else if (this.vr1?.valid) {
      badgeEl.className = 'dp-vt-badge is-locked';
      badgeEl.textContent = 'VISION LOCK';
    } else {
      badgeEl.className = 'dp-vt-badge';
      badgeEl.textContent = 'STANDBY';
    }

    if (vrxEl) vrxEl.textContent = `${dispX >= 0 ? '+' : ''}${dispX.toFixed(1)}`;
    if (vrzEl) vrzEl.textContent = `${dispZ >= 0 ? '+' : ''}${dispZ.toFixed(1)}`;
    if (vryEl) vryEl.textContent = `${dispYaw.toFixed(1)}°`;
    if (qEl) qEl.textContent = queue.length;
    if (ngEl) ngEl.textContent = factory?.ngDefectCount ?? 0;
    if (pEl) pEl.textContent = curPulse;
    if (dpEl) dpEl.textContent = dPulse;
    if (spdEl) spdEl.textContent = beltSpeedMmS;
  }

  /**
   * Highlights active stage in the UI flow diagram
   */
  highlightStage(id) {
    for (let s = 1; s <= 7; s++) {
      const el = document.getElementById(`dp-stg-${s}`);
      if (el) el.classList.toggle('active', `dp-stg-${s}` === id);
    }
  }

  /**
   * Updates all numbers, badges, and readouts on the pendant
   */
  updateLiveDisplay() {
    const dpRoot = document.getElementById('delta-teach-pendant');
    const ax0 = dpRoot ? dpRoot.querySelector('#dp-disp-ax0') : null;
    const ax1 = dpRoot ? dpRoot.querySelector('#dp-disp-ax1') : null;
    const ax2 = dpRoot ? dpRoot.querySelector('#dp-disp-ax2') : null;
    const ax3 = dpRoot ? dpRoot.querySelector('#dp-disp-ax3') : null;

    if (this.currentCoord === 'JOINT') {
      if (ax0) ax0.innerHTML = `${this.currentAngles.theta1.toFixed(1)} <small>°</small>`;
      if (ax1) ax1.innerHTML = `${this.currentAngles.theta2.toFixed(1)} <small>°</small>`;
      if (ax2) ax2.innerHTML = `${this.currentAngles.theta3.toFixed(1)} <small>°</small>`;
    } else if (this.currentCoord === 'WORLD' && this.deltaRobot) {
      const wp = this.deltaRobot.getEndEffectorWorldPosition();
      if (ax0) ax0.innerHTML = `${(wp.x * 1000).toFixed(1)} <small>mm</small>`;
      if (ax1) ax1.innerHTML = `${(wp.y * 1000).toFixed(1)} <small>mm</small>`;
      if (ax2) ax2.innerHTML = `${(wp.z * 1000).toFixed(1)} <small>mm</small>`;
    } else {
      if (ax0) ax0.innerHTML = `${this.currentPos.x.toFixed(1)} <small>mm</small>`;
      if (ax1) ax1.innerHTML = `${this.currentPos.y.toFixed(1)} <small>mm</small>`;
      if (ax2) ax2.innerHTML = `${this.currentPos.z.toFixed(1)} <small>mm</small>`;
    }
    if (ax3) ax3.innerHTML = `${this.currentYaw.toFixed(1)} <small>°</small>`;

    const dispR = document.getElementById('dp-disp-r');
    const dispTh1 = document.getElementById('dp-disp-th1');
    const dispTh2 = document.getElementById('dp-disp-th2');
    const dispTh3 = document.getElementById('dp-disp-th3');
    const dispYaw = document.getElementById('dp-disp-yaw');

    const r = Math.sqrt(this.currentPos.x * this.currentPos.x + this.currentPos.y * this.currentPos.y);
    if (dispR) dispR.textContent = `${r.toFixed(1)} mm`;

    if (dispTh1) dispTh1.textContent = `${this.currentAngles.theta1.toFixed(1)}°`;
    if (dispTh2) dispTh2.textContent = `${this.currentAngles.theta2.toFixed(1)}°`;
    if (dispTh3) dispTh3.textContent = `${this.currentAngles.theta3.toFixed(1)}°`;
    if (dispYaw) dispYaw.textContent = `${this.currentYaw.toFixed(1)}°`;

    this.updateCoordGizmo();
    this.app?.syncSingularityUI?.('delta');
    this.updateVisionTrackingTelemetry();

    // Workspace check badge
    const ws = this.kinematics.checkWorkspace(this.currentPos.x, this.currentPos.y, this.currentPos.z);
    const badge = document.getElementById('dp-ws-badge');
    const badgeText = document.getElementById('dp-ws-badge-text');
    if (badge && badgeText) {
      if (ws.valid) {
        badge.className = 'dp-workspace-status-badge badge-ok';
        badgeText.textContent = 'TRONG VÙNG LÀM VIỆC AN TOÀN (WORKSPACE OK)';
      } else {
        badge.className = 'dp-workspace-status-badge badge-danger';
        badgeText.textContent = `NGOÀI VÙNG LÀM VIỆC: ${ws.reason}`;
      }
    }

    // Vacuum indicator
    const ledVac = document.getElementById('dp-led-vacuum');
    const txtVac = document.getElementById('dp-text-vacuum');
    const dispKpa = document.getElementById('dp-disp-vacuum-kpa');
    const btnVac = document.getElementById('dp-btn-toggle-vacuum');
    if (ledVac) ledVac.classList.toggle('active', this.vacuumActive);
    if (btnVac) btnVac.classList.toggle('active', this.vacuumActive);
    if (txtVac) txtVac.textContent = this.vacuumActive ? 'TẮT GIÁC HÚT (RELEASE)' : 'BẬT GIÁC HÚT (VACUUM ON)';
    if (dispKpa) {
      dispKpa.textContent = this.vacuumActive ? '-85.0 kPa (SUCTION)' : '0.0 kPa (VENT)';
      dispKpa.style.color = this.vacuumActive ? '#4ade80' : '#94a3b8';
    }
  }

  /**
   * Sets human prompt message line
   */
  setPrompt(msg, type = 'info') {
    this.systemMessage = msg;
    this.systemMessageType = type;
    const txt = document.getElementById('dp-prompt-text');
    const pfx = document.getElementById('dp-prompt-prefix');
    const line = document.getElementById('dp-prompt-line');
    if (txt) txt.textContent = msg;
    if (pfx) {
      const pfxs = { info: '[INFO]', success: '[SUCCESS]', warning: '[WARNING]', danger: '[ERROR]' };
      pfx.textContent = pfxs[type] || '[INFO]';
    }
    if (line) {
      line.className = `dp-prompt-line type-${type}`;
    }
  }
}
