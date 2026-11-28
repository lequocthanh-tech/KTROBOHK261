import * as THREE from 'three';
import { GLTFLoader } from 'three/addons/loaders/GLTFLoader.js';
import { optimizeModelDrawCalls } from '../utils/SceneOptimizer.js?v=1.0';

/**
 * CaseErectorStation (QT-CE200)
 *
 * Automatic Industrial Case Erector & Roller Extension feeding Conveyor 3 (X = +0.50m .. +2.42m, Z = -1.45m).
 * Stores stacked flat "QUỐC THÀNH" corrugated carton blanks, erects each case via a pneumatic
 * swing-arm vacuum opener, folds bottom flaps, and discharges erected open cartons onto Conveyor 3.
 */
export class CaseErectorStation {
  constructor(scene) {
    this.scene = scene;
    this.root = new THREE.Group();
    this.root.name = 'CaseErectorStation_QT_CE200';
    this.scene.add(this.root);

    this._loader = new GLTFLoader();
    this.swingArm = null;
    this._cyclePhase = 0;

    this._buildNameplate();
    this._loadModels();
  }

  _buildNameplate() {
    const canvas = document.createElement('canvas');
    canvas.width = 512;
    canvas.height = 96;
    const ctx = canvas.getContext('2d');

    ctx.fillStyle = '#0f172a';
    ctx.fillRect(0, 0, 512, 96);
    ctx.strokeStyle = '#facc15';
    ctx.lineWidth = 4;
    ctx.strokeRect(4, 4, 504, 88);

    ctx.fillStyle = '#facc15';
    ctx.font = 'bold 26px "Segoe UI", Arial, sans-serif';
    ctx.fillText('KẸO CANDY • CE-200', 22, 38);

    ctx.fillStyle = '#38bdf8';
    ctx.font = 'bold 19px Consolas, monospace';
    ctx.fillText('AUTO CASE ERECTOR // 18 CASES/MIN', 22, 72);

    const tex = new THREE.CanvasTexture(canvas);
    tex.colorSpace = THREE.SRGBColorSpace;
    const plate = new THREE.Mesh(
      new THREE.PlaneGeometry(0.64, 0.12),
      new THREE.MeshBasicMaterial({ map: tex })
    );
    plate.position.set(1.755, 1.35, -1.092);
    plate.matrixAutoUpdate = false;
    plate.updateMatrix();
    this.root.add(plate);
  }

  _createBlankCartonTexture() {
    const c = document.createElement('canvas');
    c.width = 512;
    c.height = 256;
    const g = c.getContext('2d');
    g.fillStyle = '#c49a6c';
    g.fillRect(0, 0, 512, 256);
    g.fillStyle = 'rgba(130, 92, 54, 0.16)';
    for (let y = 0; y < 256; y += 6) {
      g.fillRect(0, y, 512, 2);
    }
    g.fillStyle = '#991b1b';
    g.strokeStyle = '#0f172a';
    g.lineWidth = 4;
    g.beginPath();
    g.roundRect(40, 32, 432, 76, 10);
    g.fill();
    g.stroke();

    g.fillStyle = '#facc15';
    g.font = 'bold 40px "Segoe UI", Arial, sans-serif';
    g.textAlign = 'center';
    g.textBaseline = 'middle';
    g.fillText('KẸO CANDY', 256, 72);

    g.fillStyle = '#0f172a';
    g.font = 'bold 20px "Segoe UI", Arial, sans-serif';
    g.fillText('CHOCO-BAR DARK 70%  •  8 THANH', 256, 148);
    g.fillStyle = '#334155';
    g.font = 'bold 16px "Segoe UI", Arial, sans-serif';
    g.fillText('ISO 22000 : 2018  •  MADE IN VIETNAM', 256, 196);

    const tex = new THREE.CanvasTexture(c);
    tex.colorSpace = THREE.SRGBColorSpace;
    tex.anisotropy = 4;
    return tex;
  }

  _loadModels() {
    this._loader.load(
      './assets/models/case_erector_machine.glb?v=1.0',
      (gltf) => {
        const model = gltf.scene;
        const preserveMats = new Set();
        const blankTex = this._createBlankCartonTexture();

        model.traverse((c) => {
          if (c.isMesh) {
            c.castShadow = true;
            c.receiveShadow = true;
            const mats = Array.isArray(c.material) ? c.material : [c.material];
            mats.forEach((m) => {
              if (!m) return;
              if (m.name && m.name.includes('CartonBlank')) {
                m.map = blankTex;
                m.needsUpdate = true;
                preserveMats.add(m);
              } else if (m.name && m.name.includes('Acrylic')) {
                m.transparent = true;
                m.opacity = 0.24;
                m.depthWrite = false;
                m.roughness = 0.08;
                c.castShadow = false;
                preserveMats.add(m);
              } else if (m.isMeshStandardMaterial) {
                m.envMapIntensity = 0.85;
              }
            });
          }
        });

        optimizeModelDrawCalls(model, {
          preserveMaterials: preserveMats,
          freezeMergedMatrices: true
        });
        model.traverse((c) => {
          c.matrixAutoUpdate = false;
          c.updateMatrix();
        });
        this.root.add(model);
      },
      undefined,
      (err) => console.warn('[CaseErectorStation] case_erector_machine.glb err:', err)
    );

    this._loader.load(
      './assets/models/case_erector_arm.glb?v=1.0',
      (gltf) => {
        const arm = gltf.scene;
        arm.position.set(1.76, 0.98, -1.20);
        arm.traverse((c) => {
          if (c.isMesh) {
            c.castShadow = true;
            c.receiveShadow = true;
          }
        });
        this.swingArm = arm;
        this.root.add(arm);
      },
      undefined,
      (err) => console.warn('[CaseErectorStation] case_erector_arm.glb err:', err)
    );
  }

  update(delta, isRunning) {
    if (!this.swingArm) return;
    if (!isRunning) {
      this.swingArm.rotation.x = THREE.MathUtils.lerp(
        this.swingArm.rotation.x,
        0.08,
        Math.min(1.0, (delta || 0.016) * 6.0)
      );
      return;
    }
    const dt = Math.min(delta || 0.016, 0.1);
    this._cyclePhase += dt * 2.2;
    this.swingArm.rotation.x = 0.05 + 0.42 * (0.5 - 0.5 * Math.cos(this._cyclePhase));
  }
}
