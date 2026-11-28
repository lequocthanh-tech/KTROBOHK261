import * as THREE from 'three';
import { GLTFLoader } from 'three/addons/loaders/GLTFLoader.js';
import { optimizeModelDrawCalls } from '../utils/SceneOptimizer.js?v=1.0';

/**
 * FactoryHallBuilder
 *
 * Wraps the existing packaging cell inside a realistic, full-scale 28m x 16m industrial
 * factory building built from Blender + Poly Haven CC0 models and PBR textures.
 * Automatically hides the roof & high-bay ceiling fixtures when Top-Down camera is active.
 */
export class FactoryHallBuilder {
  constructor(scene, factoryEnv = null) {
    this.scene = scene;
    this.factoryEnv = factoryEnv;
    this.visible = true;

    this.root = new THREE.Group();
    this.root.name = 'RealFactoryHall';
    this.scene.add(this.root);

    this.shellGroup = new THREE.Group();
    this.shellGroup.name = 'FactoryHall_ShellGroup';
    this.roofGroup = new THREE.Group();
    this.roofGroup.name = 'FactoryHall_RoofGroup';
    this.propsGroup = new THREE.Group();
    this.propsGroup.name = 'FactoryHall_PropsGroup';
    this.markingsGroup = new THREE.Group();
    this.markingsGroup.name = 'FactoryHall_FloorMarkingsGroup';

    this.root.add(this.markingsGroup, this.shellGroup, this.roofGroup, this.propsGroup);

    this._loader = new GLTFLoader();
    this._glbCache = new Map();

    this.buildFloorZoneMarkings();
    this.buildFactorySignage();
    this.loadHallShellAndRoof();
    this.loadAndPlaceIndustrialProps();
  }

  setVisible(visible) {
    this.visible = !!visible;
    this.root.visible = this.visible;
  }

  updateForCamera(camera) {
    if (!camera) return;
    const hideRoof = camera.position.y > 6.2;
    this.roofGroup.visible = this.visible && !hideRoof;
  }

  _loadGLBCached(url) {
    if (this._glbCache.has(url)) {
      return this._glbCache.get(url);
    }
    const promise = new Promise((resolve, reject) => {
      this._loader.load(
        url,
        (gltf) => {
          const model = gltf.scene;
          model.traverse((child) => {
            if (child.isMesh) {
              child.castShadow = false;
              child.receiveShadow = true;
              if (child.material) {
                const mats = Array.isArray(child.material) ? child.material : [child.material];
                mats.forEach((m) => {
                  if (m.isMeshStandardMaterial) {
                    m.envMapIntensity = 0.85;
                  }
                });
              }
            }
          });
          resolve(model);
        },
        undefined,
        (err) => reject(err)
      );
    });
    this._glbCache.set(url, promise);
    return promise;
  }

  async _placeProp(url, placements, targetGroup = this.propsGroup, castShadows = true) {
    try {
      const template = await this._loadGLBCached(url);
      for (const p of placements) {
        const inst = template.clone(true);
        inst.position.set(p.x || 0, p.y || 0, p.z || 0);
        inst.rotation.set(p.rx || 0, p.ry || 0, p.rz || 0);
        if (p.scale !== undefined) {
          if (typeof p.scale === 'number') inst.scale.setScalar(p.scale);
          else inst.scale.set(p.scale[0], p.scale[1], p.scale[2]);
        }
        inst.traverse((c) => {
          if (c.isMesh) {
            c.castShadow = castShadows && (p.castShadow !== false);
            c.receiveShadow = true;
            c.matrixAutoUpdate = false;
            c.updateMatrix();
          }
        });
        inst.updateMatrixWorld(true);
        inst.traverse((c) => {
          c.matrixAutoUpdate = false;
        });
        targetGroup.add(inst);
      }
    } catch (err) {
      console.warn(`[FactoryHallBuilder] Skipped ${url}:`, err);
    }
  }

  async loadHallShellAndRoof() {
    try {
      const shell = await this._loadGLBCached('./assets/models/factory_hall_shell.glb?v=1.0');
      shell.traverse((c) => {
        if (c.isMesh) {
          c.castShadow = false;
          c.receiveShadow = true;
          if (c.material && c.material.name && c.material.name.includes('Front_Observation_Glass')) {
            c.material.transparent = true;
            c.material.opacity = 0.14;
            c.material.depthWrite = false;
            c.material.roughness = 0.1;
          }
        }
      });
      optimizeModelDrawCalls(shell, { freezeMergedMatrices: true });
      shell.traverse((c) => { c.matrixAutoUpdate = false; });
      this.shellGroup.add(shell);
    } catch (err) {
      console.warn('[FactoryHallBuilder] Failed to load factory_hall_shell.glb:', err);
    }

    try {
      const roof = await this._loadGLBCached('./assets/models/factory_hall_roof.glb?v=1.0');
      roof.traverse((c) => {
        if (c.isMesh) {
          c.castShadow = false;
          c.receiveShadow = false;
        }
      });
      optimizeModelDrawCalls(roof, { freezeMergedMatrices: true });
      roof.traverse((c) => { c.matrixAutoUpdate = false; });
      this.roofGroup.add(roof);
    } catch (err) {
      console.warn('[FactoryHallBuilder] Failed to load factory_hall_roof.glb:', err);
    }
  }

  buildFactorySignage() {
    // 1. Main Rear-Wall SCADA Factory Banner Board
    const bannerCanvas = document.createElement('canvas');
    bannerCanvas.width = 1024;
    bannerCanvas.height = 128;
    const ctx = bannerCanvas.getContext('2d');

    ctx.fillStyle = '#071020';
    ctx.fillRect(0, 0, 1024, 128);
    ctx.strokeStyle = '#0ea5e9';
    ctx.lineWidth = 4;
    ctx.strokeRect(4, 4, 1016, 120);

    // Subtle status stripe
    ctx.fillStyle = '#eab308';
    ctx.fillRect(18, 22, 10, 84);

    ctx.fillStyle = '#f8fafc';
    ctx.font = 'bold 29px "Segoe UI", Arial, sans-serif';
    ctx.textBaseline = 'middle';
    ctx.fillText('NHÀ MÁY SẢN XUẤT VÀ ĐÓNG GÓI KẸO CANDY', 46, 48);

    ctx.fillStyle = '#38bdf8';
    ctx.font = 'bold 20px "Consolas", monospace';
    ctx.fillText('FANUC DELTA 4-DOF  |  YASKAWA GP12 6-DOF  |  KUKA KR210 PALLETIZER  |  AGV LOGISTICS', 46, 92);

    const bannerTex = new THREE.CanvasTexture(bannerCanvas);
    bannerTex.colorSpace = THREE.SRGBColorSpace;
    const bannerMat = new THREE.MeshBasicMaterial({ map: bannerTex });
    const bannerMesh = new THREE.Mesh(new THREE.PlaneGeometry(7.04, 0.68), bannerMat);
    bannerMesh.position.set(-1.0, 4.65, -7.565);
    bannerMesh.matrixAutoUpdate = false;
    bannerMesh.updateMatrix();
    this.shellGroup.add(bannerMesh);

    // 2. Loading Dock Signage Placards
    const addDockSign = (text, x, y, z, rotY) => {
      const c = document.createElement('canvas');
      c.width = 512;
      c.height = 128;
      const g = c.getContext('2d');
      g.fillStyle = '#0f172a';
      g.fillRect(0, 0, 512, 128);
      g.fillStyle = '#facc15';
      g.fillRect(0, 0, 512, 16);
      g.fillRect(0, 112, 512, 16);
      g.fillStyle = '#facc15';
      g.font = 'bold 54px "Consolas", monospace';
      g.textAlign = 'center';
      g.textBaseline = 'middle';
      g.fillText(text, 256, 66);

      const tex = new THREE.CanvasTexture(c);
      tex.colorSpace = THREE.SRGBColorSpace;
      const mesh = new THREE.Mesh(
        new THREE.PlaneGeometry(1.75, 0.44),
        new THREE.MeshBasicMaterial({ map: tex })
      );
      mesh.position.set(x, y, z);
      mesh.rotation.y = rotY;
      mesh.matrixAutoUpdate = false;
      mesh.updateMatrix();
      this.shellGroup.add(mesh);
    };

    addDockSign('DOCK 01 // OUTBOUND', -16.22, 4.22, -3.80, Math.PI / 2);
    addDockSign('DOCK 02 // SHIPPING', -16.22, 4.22, 3.20, Math.PI / 2);
    addDockSign('DOCK 03 // RECEIVING', 11.22, 4.22, -2.20, -Math.PI / 2);
  }

  buildFloorZoneMarkings() {
    // 1. Green Pedestrian Safety Walkway along Front Aisle (Z = +4.65m)
    const walkCanvas = document.createElement('canvas');
    walkCanvas.width = 512;
    walkCanvas.height = 128;
    const ctx = walkCanvas.getContext('2d');

    ctx.fillStyle = '#14532d';
    ctx.fillRect(0, 0, 512, 128);
    ctx.fillStyle = '#facc15';
    ctx.fillRect(0, 0, 512, 10);
    ctx.fillRect(0, 118, 512, 10);

    // Subtle white walking chevron arrows
    ctx.fillStyle = 'rgba(241, 245, 249, 0.35)';
    for (let x = 48; x < 512; x += 128) {
      ctx.beginPath();
      ctx.moveTo(x, 42);
      ctx.lineTo(x + 26, 64);
      ctx.lineTo(x, 86);
      ctx.lineTo(x + 12, 86);
      ctx.lineTo(x + 38, 64);
      ctx.lineTo(x + 12, 42);
      ctx.closePath();
      ctx.fill();
    }

    const walkTex = new THREE.CanvasTexture(walkCanvas);
    walkTex.colorSpace = THREE.SRGBColorSpace;
    walkTex.wrapS = THREE.RepeatWrapping;
    walkTex.repeat.set(10, 1);

    const walkway = new THREE.Mesh(
      new THREE.PlaneGeometry(25.6, 1.15),
      new THREE.MeshStandardMaterial({
        map: walkTex,
        roughness: 0.42,
        metalness: 0.1,
        polygonOffset: true,
        polygonOffsetFactor: -1
      })
    );
    walkway.rotation.x = -Math.PI / 2;
    walkway.position.set(-2.5, 0.0022, 4.65);
    walkway.receiveShadow = true;
    walkway.matrixAutoUpdate = false;
    walkway.updateMatrix();
    this.markingsGroup.add(walkway);

    // 2. Zebra Crosswalk leading to QC / Supervisor Zone (X = +5.3m, Z = +1.7..+4.05m)
    const zebraCanvas = document.createElement('canvas');
    zebraCanvas.width = 128;
    zebraCanvas.height = 256;
    const zctx = zebraCanvas.getContext('2d');
    zctx.clearRect(0, 0, 128, 256);
    zctx.fillStyle = 'rgba(248, 250, 252, 0.78)';
    for (let y = 12; y < 248; y += 44) {
      zctx.fillRect(8, y, 112, 24);
    }
    const zebraTex = new THREE.CanvasTexture(zebraCanvas);
    zebraTex.colorSpace = THREE.SRGBColorSpace;
    const crosswalk = new THREE.Mesh(
      new THREE.PlaneGeometry(1.15, 2.35),
      new THREE.MeshStandardMaterial({
        map: zebraTex,
        transparent: true,
        roughness: 0.45,
        depthWrite: false
      })
    );
    crosswalk.rotation.x = -Math.PI / 2;
    crosswalk.position.set(5.30, 0.0024, 2.90);
    crosswalk.matrixAutoUpdate = false;
    crosswalk.updateMatrix();
    this.markingsGroup.add(crosswalk);

    // 3. Helper for Painted Zone Borders (Maintenance Bay, QC Zone, Dock Staging)
    const addZoneOutline = (cx, cz, w, d, colorHex, labelText) => {
      const c = document.createElement('canvas');
      c.width = 512;
      c.height = 512;
      const g = c.getContext('2d');
      g.clearRect(0, 0, 512, 512);
      g.strokeStyle = colorHex;
      g.lineWidth = 14;
      g.strokeRect(10, 10, 492, 492);
      g.fillStyle = 'rgba(15, 23, 42, 0.35)';
      g.fillRect(18, 18, 476, 476);

      g.fillStyle = colorHex;
      g.font = 'bold 30px "Consolas", monospace';
      g.textAlign = 'center';
      g.fillText(labelText, 256, 468);

      const tex = new THREE.CanvasTexture(c);
      tex.colorSpace = THREE.SRGBColorSpace;
      const plane = new THREE.Mesh(
        new THREE.PlaneGeometry(w, d),
        new THREE.MeshStandardMaterial({
          map: tex,
          transparent: true,
          roughness: 0.42,
          depthWrite: false
        })
      );
      plane.rotation.x = -Math.PI / 2;
      plane.position.set(cx, 0.0022, cz);
      plane.matrixAutoUpdate = false;
      plane.updateMatrix();
      this.markingsGroup.add(plane);
    };

    addZoneOutline(8.60, -5.50, 3.80, 3.40, '#38bdf8', 'MAINTENANCE & TOOL BAY');
    addZoneOutline(8.60, 3.85, 3.60, 3.60, '#22c55e', 'QC & SUPERVISOR STATION');
    addZoneOutline(-14.20, -3.80, 3.20, 3.20, '#facc15', 'SHIPPING STAGING 01');
    addZoneOutline(-14.20, 3.20, 3.20, 3.20, '#facc15', 'SHIPPING STAGING 02');
  }

  loadAndPlaceIndustrialProps() {
    // 1. Overhead Bridge Crane Hoist Trolley (mounted on yellow bridge girder at X = -1.20, Y = 6.20)
    this._placeProp('./assets/models/factory_overhead_crane.glb?v=1.0', [
      { x: -1.20, y: 6.20, z: -1.15 }
    ], this.propsGroup, false);

    // 2. Loading Dock Roll-up Shutter Doors (2 on Left wall, 1 on Right wall)
    this._placeProp('./assets/models/factory_rollershutter_door.glb?v=1.0', [
      { x: -16.16, y: 0, z: -3.80, ry: Math.PI / 2 },
      { x: -16.16, y: 0, z: 3.20, ry: Math.PI / 2 },
      { x: 11.16, y: 0, z: -2.20, ry: -Math.PI / 2 }
    ], this.propsGroup, false);

    // 3. High-Bay Ceiling Lamps (parented to roofGroup so Top-Down auto-hides them!)
    const highBayPlacements = [];
    for (const hx of [-13.0, -7.5, -2.0, 3.5, 8.5]) {
      for (const hz of [-4.0, 3.8]) {
        highBayPlacements.push({ x: hx, y: 7.35, z: hz, castShadow: false });
      }
    }
    this._placeProp('./assets/models/factory_highbay_lamp.glb?v=1.0', highBayPlacements, this.roofGroup, false);

    // 4. Wall-Mounted Linear Fluorescent Fixtures
    this._placeProp('./assets/models/factory_fluorescent_light.glb?v=1.0', [
      { x: -13.5, y: 3.85, z: -7.70, castShadow: false },
      { x: -8.5, y: 3.85, z: -7.70, castShadow: false },
      { x: -3.5, y: 3.85, z: -7.70, castShadow: false },
      { x: 1.5, y: 3.85, z: -7.70, castShadow: false },
      { x: 6.5, y: 3.85, z: -7.70, castShadow: false },
      { x: 11.20, y: 2.65, z: 2.20, ry: -Math.PI / 2, castShadow: false },
      { x: 11.20, y: 2.65, z: 5.20, ry: -Math.PI / 2, castShadow: false }
    ], this.propsGroup, false);

    // 5. Circular Galvanized HVAC Ventilation Duct Runs (high along rear wall, framing banner)
    this._placeProp('./assets/models/factory_hvac_duct.glb?v=1.0', [
      { x: -11.4, y: 4.75, z: -7.32, castShadow: false },
      { x: 6.2, y: 4.75, z: -7.32, castShadow: false }
    ], this.propsGroup, false);

    // 6. Industrial Utility Pipework & Valves (along rear wall)
    this._placeProp('./assets/models/factory_utility_pipes.glb?v=1.0', [
      { x: -12.6, y: 2.85, z: -7.58, castShadow: false },
      { x: -7.8, y: 2.85, z: -7.58, castShadow: false },
      { x: 4.4, y: 2.85, z: -7.58, castShadow: false },
      { x: 8.6, y: 2.85, z: -7.58, castShadow: false }
    ], this.propsGroup, false);

    // 7. Wall Power Distribution Boxes
    this._placeProp('./assets/models/factory_power_box.glb?v=1.0', [
      { x: -3.40, y: 1.65, z: -7.74 },
      { x: 3.80, y: 1.65, z: -7.74 },
      { x: 8.80, y: 1.65, z: -7.74 }
    ]);

    // 8. Fire Extinguishers & Fire Alarm Call Points
    this._placeProp('./assets/models/factory_fire_extinguisher.glb?v=1.0', [
      { x: -5.20, y: 0, z: -7.24 },
      { x: 5.80, y: 0, z: -7.24 },
      { x: -10.70, y: 0, z: 7.24, ry: Math.PI }
    ]);
    this._placeProp('./assets/models/factory_fire_alarm.glb?v=1.0', [
      { x: -5.20, y: 1.42, z: -7.48, castShadow: false },
      { x: 5.80, y: 1.42, z: -7.48, castShadow: false },
      { x: -10.70, y: 1.42, z: 7.48, ry: Math.PI, castShadow: false }
    ]);

    // 9. Industrial CCTV Security Cameras
    this._placeProp('./assets/models/factory_cctv_camera.glb?v=1.0', [
      { x: -10.70, y: 4.35, z: -7.48, ry: 0.45, castShadow: false },
      { x: 0.30, y: 4.35, z: -7.48, ry: -0.15, castShadow: false },
      { x: 5.80, y: 4.35, z: -7.48, ry: -0.55, castShadow: false },
      { x: -5.20, y: 4.35, z: 7.48, ry: Math.PI - 0.35, castShadow: false }
    ]);

    // 10. Maintenance & Tooling Bay (Right Rear: X = +6.5..+10.5, Z = -7.0..-3.8)
    this._placeProp('./assets/models/factory_tool_cart.glb?v=1.0', [
      { x: 7.25, y: 0, z: -5.05, ry: -0.35 }
    ]);
    this._placeProp('./assets/models/factory_storage_cart.glb?v=1.0', [
      { x: 9.20, y: 0, z: -4.85, ry: 0.25 },
      { x: -14.20, y: 0, z: 1.85, ry: 0.20 }
    ]);
    this._placeProp('./assets/models/factory_steel_shelf.glb?v=1.0', [
      { x: 7.60, y: 0, z: -6.95 },
      { x: 8.95, y: 0, z: -6.95 },
      { x: 10.45, y: 0, z: 3.60, ry: -Math.PI / 2 }
    ]);
    this._placeProp('./assets/models/factory_steel_barrel.glb?v=1.0', [
      { x: 10.30, y: 0, z: -6.65 },
      { x: 10.30, y: 0, z: -6.00 },
      { x: 9.65, y: 0, z: -6.60 },
      { x: -15.30, y: 0, z: 6.15 },
      { x: -14.65, y: 0, z: 6.15 }
    ]);
    this._placeProp('./assets/models/factory_wet_floor_sign.glb?v=1.0', [
      { x: 6.45, y: 0, z: -4.15, ry: 0.40 },
      { x: -12.75, y: 0, z: -1.65, ry: -0.50 }
    ]);

    // 11. QC & Supervisor Workstation (Right Front: X = +7.0..+10.2, Z = +2.6..+5.8)
    this._placeProp('./assets/models/factory_supervisor_desk.glb?v=1.0', [
      { x: 8.35, y: 0, z: 3.65, ry: -Math.PI / 2 }
    ]);

    // 12. Warehouse Shipping Dock Staging (Left Side: X = -15.4..-12.6)
    this._placeProp('./assets/models/factory_hand_truck.glb?v=1.0', [
      { x: -14.65, y: 0, z: -5.40, ry: 0.65 }
    ]);
    this._placeProp('./assets/models/factory_cardboard_box.glb?v=1.0', [
      { x: -14.30, y: 0, z: -2.45, ry: 0.08 },
      { x: -13.75, y: 0, z: -2.45, ry: -0.05 },
      { x: -14.02, y: 0.393, z: -2.45, ry: 0.15 },
      { x: -14.15, y: 0, z: -1.80, ry: 0.32 }
    ]);
    this._placeProp('./assets/models/factory_plastic_crate.glb?v=1.0', [
      // Stacked crates near Dock 02
      { x: -14.45, y: 0, z: 5.00, ry: 0.10 },
      { x: -13.95, y: 0, z: 5.00, ry: -0.04 },
      { x: -14.20, y: 0.304, z: 5.00, ry: 0.06 },
      // Crates stocked on QC & Maintenance shelves and QC zone
      { x: 8.50, y: 0, z: 5.35, ry: 0.12 },
      { x: 8.50, y: 0.304, z: 5.35, ry: -0.05 },
      { x: 7.55, y: 0.52, z: -6.95 },
      { x: 8.95, y: 0.52, z: -6.95 },
      { x: 7.55, y: 1.06, z: -6.95 },
      { x: 10.45, y: 0.52, z: 3.60, ry: -Math.PI / 2 }
    ]);
  }
}
