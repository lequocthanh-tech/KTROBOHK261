import * as THREE from 'three';
import { GLTFLoader } from 'three/addons/loaders/GLTFLoader.js';
import { optimizeModelDrawCalls } from '../utils/SceneOptimizer.js?v=1.0';

/**
 * ArticulatedArm6DOF - Heavy/Medium Industrial 6-DOF Robotic Arm (FANUC M-10 / M-20 Series)
 * 
 * Upgraded Features for Realism & Scale:
 * - Full industrial proportion matching real packaging line cells (reaches across conveyor table).
 * - Sculpted FANUC organic casting geometry (tapered lower arm, hollow ribbing, contoured elbow, rounded spherical wrist).
 * - Realistic black corrugated cable conduits & pneumatic harness routed along joints.
 * - Heavy-duty industrial riser pedestal with triangular stiffener gussets & anchor bolts.
 * - Multi-Zone vacuum gripper manifold with spring-loaded silicone suction cups & digital vacuum display.
 * - Denavit-Hartenberg (DH) Frames {0}..{6} with billboarded axis labels & floor coordinate drop line.
 */
export class ArticulatedArm6DOF {
  constructor(options = {}) {
    // Positioned centered in corridor between Conveyor 1/2 and Conveyor 3
    this.basePosition = options.position || new THREE.Vector3(-1.25, 0, -0.86);
    
    // Joint angles in degrees (S, L, U, R, B, T)
    // Default Home Pose facing forward (+Z) over the packaging conveyor table
    this.angles = {
      s: -75.0,  // J1 (Base Swivel - faces forward toward conveyor table)
      l: -18.0,  // J2 (Lower Arm Pitch)
      u: -27.35, // J3 (Upper Arm Pitch - compensates GP12 forearm vertical offset phi=17.35°)
      r: 0.0,    // J4 (Forearm Roll)
      b: -44.65, // J5 (Wrist Bend - keeps suction cups horizontal: l+u+b = -90°)
      t: 0.0     // J6 (Tool Twist)
    };

    this.jointLimits = {
      s: { min: -170, max: 170 },
      l: { min: -85, max: 90 },
      u: { min: -110, max: 110 },
      r: { min: -140, max: 140 },
      b: { min: -135, max: 135 },
      t: { min: -360, max: 360 }
    };

    // Encoder Pulses per degree ratio (Yaskawa MotoMINI standard)
    this.pulseRatios = {
      s: 34816 / 30,    // 1160.5333 pls/deg
      l: 102400 / 90,   // 1137.7777 pls/deg
      u: 51200 / 90,    // 568.8888 pls/deg
      r: 10204 / 30,    // 340.1333 pls/deg
      b: 10204 / 30,    // 340.1333 pls/deg
      t: 10204 / 30     // 340.1333 pls/deg
    };

    this.dhVisible = false;
    this.root = new THREE.Group();
    this.root.name = "Yaskawa_GP12_ArticulatedArm6DOF";
    this.root.position.copy(this.basePosition);

    this.dhHelpers = [];
    this._gltfLoader = new GLTFLoader();

    this.initMaterials();
    this.buildRobotAssembly();
    this.buildDHFrames();
    this.buildFloorDropLine();
    this.setDHVisible(false);

    // Initial joint state update
    this.updateJoints();
  }

  initMaterials() {
    // Signature FANUC Industrial Gloss Yellow
    this.matFanucYellow = new THREE.MeshStandardMaterial({
      color: 0xfed100, // Vibrant FANUC Yellow
      roughness: 0.26,
      metalness: 0.16
    });

    // Dark Cast Iron / Motor Housing
    this.matCastDark = new THREE.MeshStandardMaterial({
      color: 0x1f2937,
      roughness: 0.5,
      metalness: 0.65
    });

    // Machined Steel & Joint Bearings
    this.matJointSteel = new THREE.MeshStandardMaterial({
      color: 0x94a3b8,
      roughness: 0.25,
      metalness: 0.85
    });

    // Polished Chrome
    this.matChrome = new THREE.MeshStandardMaterial({
      color: 0xf1f5f9,
      roughness: 0.15,
      metalness: 0.95
    });

    // Industrial Pedestal (Coated Steel)
    this.matPedestal = new THREE.MeshStandardMaterial({
      color: 0x1e293b,
      roughness: 0.55,
      metalness: 0.5
    });

    // Flexible Black Corrugated Cable Conduit
    this.matConduit = new THREE.MeshStandardMaterial({
      color: 0x111827,
      roughness: 0.65,
      metalness: 0.3
    });

    // Gripper Aluminum Plenum Block
    this.matGripperWhite = new THREE.MeshStandardMaterial({
      color: 0xf8fafc,
      roughness: 0.25,
      metalness: 0.4
    });

    // Suction Cups (Silicone Blue)
    this.matSuctionCups = new THREE.MeshStandardMaterial({
      color: 0x0284c7,
      roughness: 0.4,
      metalness: 0.1
    });
  }

  createLabelSprite(text) {
    const canvas = document.createElement('canvas');
    canvas.width = 128;
    canvas.height = 64;
    const ctx = canvas.getContext('2d');

    // SCADA style framed badge
    ctx.fillStyle = 'rgba(15, 23, 42, 0.9)';
    ctx.strokeStyle = '#06b6d4';
    ctx.lineWidth = 3;
    ctx.beginPath();
    ctx.roundRect(8, 8, 112, 48, 10);
    ctx.fill();
    ctx.stroke();

    ctx.font = 'bold 26px "JetBrains Mono", Consolas, monospace';
    ctx.fillStyle = '#fed100';
    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';
    ctx.fillText(text, 64, 32);

    const texture = new THREE.CanvasTexture(canvas);
    const spriteMat = new THREE.SpriteMaterial({
      map: texture,
      depthTest: false,
      transparent: true
    });
    const sprite = new THREE.Sprite(spriteMat);
    sprite.scale.set(0.24, 0.12, 1);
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
        console.warn(`[ArticulatedArm6DOF] Failed to load ${url}:`, err);
      }
    );
  }

  buildRobotAssembly() {
    // =========================================================================
    // 1. HEAVY-DUTY INDUSTRIAL RISER PEDESTAL
    // Elevated so the robot arm naturally overlooks and reaches the conveyor ($0.85m)
    // =========================================================================
    const pedHeight = 0.52;
    this.pedestalGroup = new THREE.Group();
    this.pedestalGroup.name = "RobotPedestal";

    // Bottom Mounting Flange (Diameter 0.48m — clear of Conveyor 1 & 3 rails)
    const btmFlangeGeo = new THREE.CylinderGeometry(0.22, 0.24, 0.035, 32);
    const btmFlange = new THREE.Mesh(btmFlangeGeo, this.matPedestal);
    btmFlange.position.y = 0.0175;
    btmFlange.castShadow = true;
    btmFlange.receiveShadow = true;
    this.pedestalGroup.add(btmFlange);

    // Stiffener Triangular Gussets (8 gussets around base)
    const gussetShape = new THREE.Shape();
    gussetShape.moveTo(0, 0);
    gussetShape.lineTo(0.12, 0);
    gussetShape.lineTo(0, 0.22);
    gussetShape.closePath();
    const gussetExtrude = { depth: 0.02, bevelEnabled: false };
    const gussetGeo = new THREE.ExtrudeGeometry(gussetShape, gussetExtrude);
    gussetGeo.center();

    for (let i = 0; i < 8; i++) {
      const ang = (i * Math.PI) / 4;
      const gusset = new THREE.Mesh(gussetGeo, this.matPedestal);
      gusset.position.set(0.175 * Math.cos(ang), 0.13, 0.175 * Math.sin(ang));
      gusset.rotation.y = -ang + Math.PI / 2;
      gusset.castShadow = true;
      this.pedestalGroup.add(gusset);
    }

    // Main Steel Column
    const colGeo = new THREE.CylinderGeometry(0.18, 0.20, pedHeight - 0.04, 32);
    const column = new THREE.Mesh(colGeo, this.matPedestal);
    column.position.y = (pedHeight - 0.04) / 2 + 0.02;
    column.castShadow = true;
    column.receiveShadow = true;
    this.pedestalGroup.add(column);

    // Top Adapter Flange
    const topFlangeGeo = new THREE.CylinderGeometry(0.24, 0.24, 0.04, 32);
    const topFlange = new THREE.Mesh(topFlangeGeo, this.matCastDark);
    topFlange.position.y = pedHeight;
    topFlange.castShadow = true;
    this.pedestalGroup.add(topFlange);

    this.root.add(this.pedestalGroup);

    // =========================================================================
    // FRAME {0}: ROBOT FIXED BASE CASTING (Yaskawa GP12 GLB)
    // =========================================================================
    this.frame0 = new THREE.Group();
    this.frame0.position.y = pedHeight + 0.02;
    this.frame0.name = "Frame_0_Base";
    this._loadGLBPart('assets/models/yaskawa_gp12_base.glb?v=3', this.frame0);

    // =========================================================================
    // FRAME {1}: JOINT 1 (S - Base Swivel / Turret around Y)
    // =========================================================================
    this.j1Group = new THREE.Group();
    this.j1Group.position.y = 0.12;
    this.j1Group.name = "Joint1_S_Turret";
    this._loadGLBPart('assets/models/yaskawa_gp12_j1.glb?v=3', this.j1Group);
    this.frame0.add(this.j1Group);

    // =========================================================================
    // FRAME {2}: JOINT 2 (L - Lower Arm Pitch around Z)
    // Link Length a2 = 0.74m, Shoulder Offset a1 = 0.155m
    // =========================================================================
    this.link2Length = 0.74;
    this.j2Group = new THREE.Group();
    this.j2Group.position.set(0.155, 0.30, 0); // Shoulder pivot axis (exact GP12 a1 offset)
    this.j2Group.name = "Joint2_L_LowerArm";
    this._loadGLBPart('assets/models/yaskawa_gp12_j2.glb?v=3', this.j2Group);
    this.j1Group.add(this.j2Group);

    // =========================================================================
    // FRAME {3}: JOINT 3 (U - Upper Arm Pitch around Z)
    // =========================================================================
    this.link3Length = 0.65;
    this.j3Group = new THREE.Group();
    this.j3Group.position.set(0, this.link2Length, 0); // Elbow pivot point
    this.j3Group.name = "Joint3_U_UpperArm";
    this._loadGLBPart('assets/models/yaskawa_gp12_j3.glb?v=3', this.j3Group);
    this.j2Group.add(this.j3Group);

    // =========================================================================
    // FRAME {4}: JOINT 4 (R - Forearm Roll around X)
    // Mounted at exact GP12 forearm collar offset (+0.65m X, +0.25m Y from J3)
    // =========================================================================
    this.j4Group = new THREE.Group();
    this.j4Group.position.set(this.link3Length, 0.25, 0);
    this.j4Group.name = "Joint4_R_ForearmRoll";
    this._loadGLBPart('assets/models/yaskawa_gp12_j4.glb?v=3', this.j4Group);
    this.j3Group.add(this.j4Group);

    // =========================================================================
    // FRAME {5}: JOINT 5 (B - Spherical Wrist Bend / Pitch around Z)
    // Center of Spherical Wrist (0.65 + 0.15 = 0.80m X, 0.25m Y from J3)
    // =========================================================================
    this.j5Group = new THREE.Group();
    this.j5Group.position.set(0.15, 0, 0); // Wrist center
    this.j5Group.name = "Joint5_B_SphericalWrist";
    this._loadGLBPart('assets/models/yaskawa_gp12_j5.glb?v=3', this.j5Group);
    this.j4Group.add(this.j5Group);

    // =========================================================================
    // FRAME {6}: JOINT 6 (T - Flange Twist around X) & Large Vacuum Gripper
    // =========================================================================
    this.j6Group = new THREE.Group();
    this.j6Group.position.set(0.11, 0, 0); // Tool mounting flange
    this.j6Group.name = "Joint6_T_ToolFlange";
    this._loadGLBPart('assets/models/yaskawa_gp12_j6.glb?v=3', this.j6Group);

    // Build the authentic packaging vacuum gripper
    this.buildVacuumGripper();

    this.j5Group.add(this.j6Group);
    this.root.add(this.frame0);
  }

  buildVacuumGripper() {
    this.gripperGroup = new THREE.Group();
    this.gripperGroup.name = "PackagingVacuumGripper_Large";
    this.gripperGroup.position.set(0.0, 0, 0);

    // Fallback hình khối đơn giản (ẩn đi khi load xong yaskawa_gp12_eoat.glb)
    const eoatFallback = new THREE.Group();
    eoatFallback.name = "Yaskawa_GP12_EOAT_Fallback";
    this.gripperGroup.add(eoatFallback);

    // Main Anodized Aluminum Plenum Chamber (Large box matching video)
    // Sized to grip a full collated pack (0.24m x 0.20m x 0.09m)
    const boxGeo = new THREE.BoxGeometry(0.10, 0.24, 0.20);
    boxGeo.translate(0.05, 0, 0);
    const boxMesh = new THREE.Mesh(boxGeo, this.matGripperWhite);
    boxMesh.castShadow = true;
    boxMesh.receiveShadow = true;
    eoatFallback.add(boxMesh);

    // Pneumatic solenoid valve block on top
    const valveGeo = new THREE.BoxGeometry(0.06, 0.08, 0.08);
    valveGeo.translate(0.04, 0.14, 0);
    const valveMesh = new THREE.Mesh(valveGeo, this.matCastDark);
    eoatFallback.add(valveMesh);

    // Illuminated digital vacuum display (khớp cửa sổ trên đồng hồ áp suất GLB)
    const ledDispGeo = new THREE.PlaneGeometry(0.032, 0.014);
    const ledDispMat = new THREE.MeshBasicMaterial({ color: 0x22c55e });
    const ledDisp = new THREE.Mesh(ledDispGeo, ledDispMat);
    ledDisp.position.set(0.042, 0.136, 0.0585);
    this.gripperGroup.add(ledDisp);

    // Coiled blue pneumatic air line
    const coilGeo = new THREE.TorusGeometry(0.025, 0.006, 8, 20);
    const coilMat = new THREE.MeshStandardMaterial({ color: 0x0284c7 });
    const coil = new THREE.Mesh(coilGeo, coilMat);
    coil.position.set(0.02, 0.16, -0.05);
    coil.rotation.y = Math.PI / 2;
    eoatFallback.add(coil);

    // 8 Spring-loaded Silicone Suction Cups arranged in a 4x2 matrix
    this.suctionCups = [];
    const cupRows = [-0.075, -0.025, 0.025, 0.075];
    const cupCols = [-0.05, 0.05];

    cupRows.forEach(ry => {
      cupCols.forEach(rz => {
        const cupUnit = new THREE.Group();
        cupUnit.position.set(0.10, ry, rz);

        // Spring compensator shaft
        const springGeo = new THREE.CylinderGeometry(0.008, 0.008, 0.035, 12);
        springGeo.rotateZ(Math.PI / 2);
        const spring = new THREE.Mesh(springGeo, this.matChrome);
        cupUnit.add(spring);

        // Silicone bellows suction cup
        const cupGeo = new THREE.CylinderGeometry(0.024, 0.016, 0.028, 16);
        cupGeo.rotateZ(Math.PI / 2);
        const cup = new THREE.Mesh(cupGeo, this.matSuctionCups);
        cup.position.x = 0.025;
        cupUnit.add(cup);

        eoatFallback.add(cupUnit);
        this.suctionCups.push(cupUnit);
      });
    });

    // Tải đầu gắp hút chân không 8 núm chi tiết cao từ Blender & CAD (.glb)
    this._loadGLBPart('assets/models/yaskawa_gp12_eoat.glb?v=1.0', this.gripperGroup, eoatFallback);

    // Tool Center Point (TCP) at vacuum suction cup face (keeps d6 = 0.11 + 0.165 = 0.275m)
    this.tcpMarker = new THREE.Group();
    this.tcpMarker.position.set(0.165, 0, 0);
    this.gripperGroup.add(this.tcpMarker);

    this.j6Group.add(this.gripperGroup);
  }

  buildCableDresspack() {
    // Black corrugated flexible conduit running along lower arm
    const conduitGeo1 = new THREE.CylinderGeometry(0.022, 0.022, this.link2Length * 0.75, 12);
    conduitGeo1.translate(0.11, this.link2Length * 0.5, 0.10);
    const conduit1 = new THREE.Mesh(conduitGeo1, this.matConduit);
    this.j2Group.add(conduit1);

    // Black conduit along upper arm
    const conduitGeo2 = new THREE.CylinderGeometry(0.020, 0.020, this.link3Length * 0.75, 12);
    conduitGeo2.rotateZ(Math.PI / 2);
    conduitGeo2.translate(this.link3Length * 0.5, 0.10, 0.09);
    const conduit2 = new THREE.Mesh(conduitGeo2, this.matConduit);
    this.j3Group.add(conduit2);
  }

  buildDHFrames() {
    this.dhFramesGroup = new THREE.Group();
    this.dhFramesGroup.name = "DHFramesGroup";

    const frameDefs = [
      { parent: this.frame0, name: "{0}", offset: new THREE.Vector3(0, 0.06, 0) },
      { parent: this.j1Group, name: "{1}", offset: new THREE.Vector3(0, 0.12, 0) },
      { parent: this.j2Group, name: "{2}", offset: new THREE.Vector3(0, 0, 0.18) },
      { parent: this.j3Group, name: "{3}", offset: new THREE.Vector3(0, 0, 0.18) },
      { parent: this.j4Group, name: "{4}", offset: new THREE.Vector3(0.08, 0.12, 0) },
      { parent: this.j5Group, name: "{5}", offset: new THREE.Vector3(0, 0, 0.12) },
      { parent: this.j6Group, name: "{6}", offset: new THREE.Vector3(0.15, 0, 0) }
    ];

    frameDefs.forEach(def => {
      const frameObj = new THREE.Group();
      frameObj.position.copy(def.offset);

      const axes = new THREE.AxesHelper(0.22);
      axes.renderOrder = 999;
      axes.material.depthTest = false;
      axes.material.linewidth = 2;
      frameObj.add(axes);

      const label = this.createLabelSprite(def.name);
      label.position.set(0.10, 0.10, 0.10);
      label.renderOrder = 1000;
      frameObj.add(label);

      def.parent.add(frameObj);
      this.dhHelpers.push(frameObj);
    });

    this.root.add(this.dhFramesGroup);
  }

  buildFloorDropLine() {
    this.dropLineGroup = new THREE.Group();
    this.dropLineGroup.name = "FloorProjectionDropLine";

    // Pre-allocated static buffer to avoid GC frame drops
    this.dropLinePositions = new Float32Array(6);
    const lineGeo = new THREE.BufferGeometry();
    lineGeo.setAttribute('position', new THREE.BufferAttribute(this.dropLinePositions, 3));

    this.dropLineMat = new THREE.LineDashedMaterial({
      color: 0x06b6d4,
      dashSize: 0.05,
      gapSize: 0.025,
      linewidth: 2,
      depthTest: false,
      transparent: true,
      opacity: 0.85
    });

    this.dropLine = new THREE.Line(lineGeo, this.dropLineMat);
    this.dropLine.renderOrder = 998;
    this.dropLineGroup.add(this.dropLine);

    // Floor Target Crosshair Ring
    const ringGeo = new THREE.RingGeometry(0.08, 0.11, 32);
    ringGeo.rotateX(-Math.PI / 2);
    const ringMat = new THREE.MeshBasicMaterial({
      color: 0x06b6d4,
      side: THREE.DoubleSide,
      transparent: true,
      opacity: 0.8,
      depthTest: false
    });
    this.targetRing = new THREE.Mesh(ringGeo, ringMat);
    this.targetRing.renderOrder = 998;
    this.dropLineGroup.add(this.targetRing);

    // Floor coordinate label sprite
    this.floorCoordSprite = this.createLabelSprite("TCP: [0, 0, 0]");
    this.floorCoordSprite.scale.set(0.45, 0.22, 1);
    this.floorCoordSprite.renderOrder = 1000;
    this.dropLineGroup.add(this.floorCoordSprite);

    this.root.add(this.dropLineGroup);
  }

  setJointAngles(sDeg, lDeg, uDeg, rDeg, bDeg, tDeg) {
    if (sDeg !== undefined) this.angles.s = sDeg;
    if (lDeg !== undefined) this.angles.l = lDeg;
    if (uDeg !== undefined) this.angles.u = uDeg;
    if (rDeg !== undefined) this.angles.r = rDeg;
    if (bDeg !== undefined) this.angles.b = bDeg;
    if (tDeg !== undefined) this.angles.t = tDeg;

    this.updateJoints();
  }

  updateJoints() {
    this.j1Group.rotation.y = THREE.MathUtils.degToRad(this.angles.s);
    this.j2Group.rotation.z = THREE.MathUtils.degToRad(this.angles.l);
    this.j3Group.rotation.z = THREE.MathUtils.degToRad(this.angles.u);
    this.j4Group.rotation.x = THREE.MathUtils.degToRad(this.angles.r);
    this.j5Group.rotation.z = THREE.MathUtils.degToRad(this.angles.b);
    this.j6Group.rotation.x = THREE.MathUtils.degToRad(this.angles.t);

    this.updateDropLine();
  }

  updateDropLine() {
    if (!this.dhVisible || !this.tcpMarker) return;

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
    this.floorCoordSprite.position.set(localBottom.x + 0.18, localBottom.y + 0.12, localBottom.z);
  }

  setDHVisible(visible) {
    this.dhVisible = visible;
    this.dhHelpers.forEach(helper => {
      helper.visible = visible;
    });
    this.dropLineGroup.visible = visible;
  }

  getJointAngles() {
    return { ...this.angles };
  }

  getJointPulses() {
    return {
      s: Math.round(this.angles.s * this.pulseRatios.s),
      l: Math.round(this.angles.l * this.pulseRatios.l),
      u: Math.round(this.angles.u * this.pulseRatios.u),
      r: Math.round(this.angles.r * this.pulseRatios.r),
      b: Math.round(this.angles.b * this.pulseRatios.b),
      t: Math.round(this.angles.t * this.pulseRatios.t)
    };
  }

  getTCPWorldPosition() {
    const tcp = new THREE.Vector3();
    if (this.tcpMarker) {
      this.tcpMarker.getWorldPosition(tcp);
    }
    return tcp;
  }
}
