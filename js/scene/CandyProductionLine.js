import * as THREE from 'three';
import { GLTFLoader } from 'three/addons/loaders/GLTFLoader.js';
import { optimizeModelDrawCalls } from '../utils/SceneOptimizer.js?v=1.0';

/**
 * CandyProductionLine
 *
 * Upstream Confectionery Production & Horizontal Flow-Wrap Machine (HFFS-600):
 *  - Chocolate Tempering Tank & Molding Depositor (X = +8.65 .. +9.70m)
 *  - Refrigerated Chocolate Cooling Tunnel + Glycol Chiller (X = +6.75 .. +8.65m)
 *  - Horizontal Flow-Wrap Machine with Overhead Foil Reel & Rotary Crimping Jaws (X = +4.15 .. +6.75m)
 *  - Feeds directly through the PVC discharge curtain into Conveyor 1 (X = +4.15m, Z = -0.32m)
 */
export class CandyProductionLine {
  constructor(scene) {
    this.scene = scene;
    this.visible = true;

    this.root = new THREE.Group();
    this.root.name = 'UpstreamCandyProductionLine';
    this.scene.add(this.root);

    this._loader = new GLTFLoader();
    this.filmRoll = null;
    this.upperJaw = null;
    this.lowerJaw = null;
    this.nakedBars = [];

    this._hmiCanvas = null;
    this._hmiCtx = null;
    this._hmiTex = null;
    this._hmiUpdateTimer = 0;
    this._lastHmiKey = '';

    this._buildOperatorHMIScreen();
    this._loadStaticMachine();
    this._loadAnimatedParts();
  }

  setVisible(visible) {
    this.visible = !!visible;
    this.root.visible = this.visible;
  }

  _buildOperatorHMIScreen() {
    const canvas = document.createElement('canvas');
    canvas.width = 512;
    canvas.height = 360;
    this._hmiCanvas = canvas;
    this._hmiCtx = canvas.getContext('2d');

    const tex = new THREE.CanvasTexture(canvas);
    tex.colorSpace = THREE.SRGBColorSpace;
    this._hmiTex = tex;

    const screenMesh = new THREE.Mesh(
      new THREE.PlaneGeometry(0.32, 0.22),
      new THREE.MeshBasicMaterial({ map: tex })
    );

    // Match HFFS_HMIBox position (5.26, 1.48, -0.32 + 0.56 = 0.24) and tilt
    const pivot = new THREE.Group();
    pivot.position.set(5.26, 1.48, 0.24);
    pivot.rotation.order = 'YXZ';
    pivot.rotation.y = THREE.MathUtils.degToRad(-18);
    pivot.rotation.x = THREE.MathUtils.degToRad(-16);
    screenMesh.position.set(0, 0, 0.032);
    pivot.add(screenMesh);

    pivot.traverse((o) => {
      o.matrixAutoUpdate = false;
      o.updateMatrix();
    });
    this.root.add(pivot);

    this._redrawHMI(false, 0.28);
  }

  _redrawHMI(isRunning, speedConveyor1) {
    if (!this._hmiCtx || !this._hmiTex) return;
    const ppm = isRunning ? Math.round((speedConveyor1 / 0.28) * 32) : 0;
    const key = `${isRunning ? 1 : 0}_${ppm}`;
    if (key === this._lastHmiKey) return;
    this._lastHmiKey = key;

    const ctx = this._hmiCtx;
    ctx.fillStyle = '#09111e';
    ctx.fillRect(0, 0, 512, 360);

    // Header bar
    ctx.fillStyle = '#0f2744';
    ctx.fillRect(0, 0, 512, 54);
    ctx.fillStyle = '#38bdf8';
    ctx.font = 'bold 24px Consolas, monospace';
    ctx.fillText('HFFS-600 FLOW WRAPPER', 18, 35);

    // Status pill
    ctx.fillStyle = isRunning ? '#14532d' : '#334155';
    ctx.fillRect(18, 72, 476, 56);
    ctx.strokeStyle = isRunning ? '#22c55e' : '#64748b';
    ctx.lineWidth = 3;
    ctx.strokeRect(18, 72, 476, 56);
    ctx.fillStyle = isRunning ? '#4ade80' : '#cbd5e1';
    ctx.font = 'bold 28px Consolas, monospace';
    ctx.fillText(isRunning ? '● STATUS: RUNNING' : '○ STATUS: STANDBY', 36, 110);

    // Metrics
    const rows = [
      ['OUTPUT SPEED:', `${ppm} BARS/MIN`, '#facc15'],
      ['ROTARY SEALER:', '135.0 °C  [OK]', '#38bdf8'],
      ['COOLING TUNNEL:', '12.0 °C   [CHILLED]', '#67e8f9'],
      ['FOIL FILM REEL:', 'CANDY BAR 70%', '#f87171']
    ];
    rows.forEach(([label, val, col], idx) => {
      const y = 172 + idx * 44;
      ctx.fillStyle = '#94a3b8';
      ctx.font = '20px Consolas, monospace';
      ctx.fillText(label, 22, y);
      ctx.fillStyle = col;
      ctx.font = 'bold 21px Consolas, monospace';
      ctx.fillText(val, 224, y);
    });

    this._hmiTex.needsUpdate = true;
  }

  _loadStaticMachine() {
    this._loader.load(
      './assets/models/candy_production_line.glb?v=1.0',
      (gltf) => {
        const model = gltf.scene;
        const preserveMats = new Set();

        model.traverse((c) => {
          if (c.isMesh) {
            c.castShadow = true;
            c.receiveShadow = true;
            const mats = Array.isArray(c.material) ? c.material : [c.material];
            mats.forEach((m) => {
              if (!m) return;
              if (m.name && m.name.includes('Acrylic')) {
                m.transparent = true;
                m.opacity = 0.24;
                m.depthWrite = false;
                m.roughness = 0.08;
                c.castShadow = false;
                preserveMats.add(m);
              } else if (m.isMeshStandardMaterial) {
                m.envMapIntensity = 0.90;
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
      (err) => {
        console.warn('[CandyProductionLine] Failed to load candy_production_line.glb:', err);
      }
    );
  }

  _loadAnimatedParts() {
    // 1. Overhead Jumbo Foil Reel
    this._loader.load(
      './assets/models/candy_film_roll.glb?v=1.0',
      (gltf) => {
        const roll = gltf.scene;
        roll.position.set(5.95, 1.72, -0.32);
        roll.traverse((c) => {
          if (c.isMesh) {
            c.castShadow = true;
            c.receiveShadow = true;
          }
        });
        this.filmRoll = roll;
        this.root.add(roll);
      },
      undefined,
      (err) => console.warn('[CandyProductionLine] candy_film_roll.glb err:', err)
    );

    // 2. Counter-Rotating Rotary Sealing Crimp Jaws inside clear hood
    this._loader.load(
      './assets/models/candy_crimp_jaw.glb?v=1.0',
      (gltf) => {
        const upper = gltf.scene;
        upper.position.set(4.96, 0.965, -0.32);
        upper.traverse((c) => {
          if (c.isMesh) {
            c.castShadow = false;
            c.receiveShadow = true;
          }
        });
        const lower = upper.clone(true);
        lower.position.set(4.96, 0.795, -0.32);
        lower.rotation.z = Math.PI / 2;

        this.upperJaw = upper;
        this.lowerJaw = lower;
        this.root.add(upper, lower);
      },
      undefined,
      (err) => console.warn('[CandyProductionLine] candy_crimp_jaw.glb err:', err)
    );

    // 3. Pool of 8 Naked Molded Chocolate Bars moving through Cooling Tunnel -> Forming Shoulder
    this._loader.load(
      './assets/models/candy_bar_naked.glb?v=1.0',
      (gltf) => {
        const template = gltf.scene;
        template.traverse((c) => {
          if (c.isMesh) {
            c.castShadow = true;
            c.receiveShadow = true;
          }
        });

        const startX = 9.02;
        const endX = 5.72;
        const count = 8;
        const span = startX - endX;

        for (let i = 0; i < count; i++) {
          const bar = template.clone(true);
          const x = endX + (i / count) * span;
          bar.position.set(x, 0.872, -0.32);
          this.root.add(bar);
          this.nakedBars.push(bar);
        }
      },
      undefined,
      (err) => console.warn('[CandyProductionLine] candy_bar_naked.glb err:', err)
    );
  }

  update(delta, isRunning, speedConveyor1 = 0.28) {
    if (!this.visible) return;
    const dt = Math.min(delta || 0.016, 0.1);

    this._hmiUpdateTimer += dt;
    if (this._hmiUpdateTimer >= 0.25) {
      this._hmiUpdateTimer = 0;
      this._redrawHMI(!!isRunning, speedConveyor1);
    }

    if (!isRunning) return;

    const spd = Math.max(0.05, speedConveyor1);

    // Unwind overhead foil film roll cleanly
    if (this.filmRoll) {
      this.filmRoll.rotation.z += (spd / 0.20) * dt;
    }

    // Counter-rotate rotary crimping jaws synchronized with bar pitch
    if (this.upperJaw && this.lowerJaw) {
      const jawOmega = (spd / 0.085) * 1.4;
      this.upperJaw.rotation.z += jawOmega * dt;
      this.lowerJaw.rotation.z -= jawOmega * dt;
    }

    // Advance naked molded chocolate bars from Depositor (X=9.02) -> Cooling Tunnel -> Forming Shoulder (X=5.72)
    if (this.nakedBars.length > 0) {
      const startX = 9.02;
      const endX = 5.72;
      for (const bar of this.nakedBars) {
        bar.position.x -= spd * dt;
        if (bar.position.x < endX) {
          bar.position.x += (startX - endX);
        }
      }
    }
  }
}
