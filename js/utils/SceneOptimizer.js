import * as THREE from 'three';
import { mergeGeometries } from 'three/addons/utils/BufferGeometryUtils.js';

function getMaterialMergeKey(mat, preserveMaterials) {
  if (!mat) return 'null';
  if (preserveMaterials && preserveMaterials.has(mat)) {
    return `preserve:${mat.uuid}`;
  }
  if (mat.isShaderMaterial || mat.isRawShaderMaterial) {
    return `shader:${mat.uuid}`;
  }

  const colorHex = mat.color ? mat.color.getHexString() : '';
  const emissiveHex = mat.emissive ? mat.emissive.getHexString() : '';
  const texIds = [
    mat.map?.uuid || '',
    mat.normalMap?.uuid || '',
    mat.roughnessMap?.uuid || '',
    mat.metalnessMap?.uuid || '',
    mat.emissiveMap?.uuid || '',
    mat.aoMap?.uuid || '',
    mat.alphaMap?.uuid || '',
    mat.bumpMap?.uuid || '',
    mat.envMap?.uuid || ''
  ].join(',');

  return [
    mat.type,
    colorHex,
    emissiveHex,
    mat.emissiveIntensity ?? 1,
    mat.roughness ?? '',
    mat.metalness ?? '',
    mat.opacity ?? 1,
    mat.transparent ? 1 : 0,
    mat.alphaTest ?? 0,
    mat.depthWrite ? 1 : 0,
    mat.side ?? THREE.FrontSide,
    mat.vertexColors ? 1 : 0,
    mat.flatShading ? 1 : 0,
    mat.toneMapped !== false ? 1 : 0,
    texIds
  ].join('|');
}

function getAttributeSignature(geo) {
  const attrs = Object.keys(geo.attributes).sort().join(',');
  return `${attrs}|${geo.index ? 'idx' : 'nonidx'}`;
}

/**
 * Gộp các mesh tĩnh có cùng vật liệu và cấu trúc thuộc tính thành 1 draw call duy nhất,
 * giữ nguyên 100% hình học, pháp tuyến, UV và màu sắc vật liệu.
 */
export function optimizeModelDrawCalls(root, options = {}) {
  if (!root) return root;

  const {
    preserveMaterials = null,
    deduplicateMaterials = true,
    freezeMergedMatrices = true
  } = options;

  root.updateMatrixWorld(true);
  const invRootMatrix = new THREE.Matrix4().copy(root.matrixWorld).invert();
  const batches = new Map();
  const relMatrix = new THREE.Matrix4();

  root.traverse((child) => {
    if (
      !child.isMesh ||
      child.isInstancedMesh ||
      child.isSkinnedMesh ||
      !child.visible ||
      !child.geometry ||
      Array.isArray(child.material) ||
      (child.morphTargetInfluences && child.morphTargetInfluences.length > 0)
    ) {
      return;
    }

    const posAttr = child.geometry.getAttribute('position');
    if (!posAttr || posAttr.count === 0) return;

    relMatrix.multiplyMatrices(invRootMatrix, child.matrixWorld);
    if (relMatrix.determinant() <= 0) return;

    const mat = child.material;
    const matKey = deduplicateMaterials
      ? getMaterialMergeKey(mat, preserveMaterials)
      : `uuid:${mat?.uuid || 'null'}`;
    const attrSig = getAttributeSignature(child.geometry);
    const shadowKey = `${child.castShadow ? 1 : 0}${child.receiveShadow ? 1 : 0}`;
    const batchKey = `${matKey}::${attrSig}::${shadowKey}`;

    let batch = batches.get(batchKey);
    if (!batch) {
      batch = {
        material: mat,
        castShadow: child.castShadow,
        receiveShadow: child.receiveShadow,
        items: []
      };
      batches.set(batchKey, batch);
    }

    batch.items.push({
      mesh: child,
      matrix: relMatrix.clone()
    });
  });

  const mergedParentsToCheck = new Set();
  const disposedCandidates = new Set();

  for (const batch of batches.values()) {
    if (batch.items.length < 2) continue;

    const preparedGeos = [];
    for (const item of batch.items) {
      const geo = item.mesh.geometry.clone();
      geo.applyMatrix4(item.matrix);
      preparedGeos.push(geo);
    }

    let mergedGeo = null;
    try {
      mergedGeo = mergeGeometries(preparedGeos, false);
    } catch (err) {
      mergedGeo = null;
    }

    for (const geo of preparedGeos) {
      geo.dispose();
    }

    if (!mergedGeo) continue;

    mergedGeo.computeBoundingBox();
    mergedGeo.computeBoundingSphere();

    const mergedMesh = new THREE.Mesh(mergedGeo, batch.material);
    mergedMesh.name = `${root.name || 'MergedModel'}_Batch`;
    mergedMesh.castShadow = batch.castShadow;
    mergedMesh.receiveShadow = batch.receiveShadow;
    if (freezeMergedMatrices) {
      mergedMesh.matrixAutoUpdate = false;
      mergedMesh.updateMatrix();
    }

    for (const item of batch.items) {
      const parent = item.mesh.parent;
      if (parent) {
        parent.remove(item.mesh);
        mergedParentsToCheck.add(parent);
      }
      if (item.mesh.geometry) {
        disposedCandidates.add(item.mesh.geometry);
      }
    }

    root.add(mergedMesh);
  }

  // Chỉ dispose geometry cũ nếu không còn mesh nào trong root tham chiếu tới
  if (disposedCandidates.size > 0) {
    const stillUsed = new Set();
    root.traverse((child) => {
      if (child.isMesh && child.geometry) {
        stillUsed.add(child.geometry);
      }
    });
    for (const geo of disposedCandidates) {
      if (!stillUsed.has(geo)) geo.dispose();
    }
  }

  // Dọn các Group rỗng sau khi gộp mesh
  for (const node of mergedParentsToCheck) {
    let curr = node;
    while (curr && curr !== root && curr.children.length === 0 && !curr.isMesh && !curr.isLight && !curr.isCamera) {
      const parent = curr.parent;
      if (parent) parent.remove(curr);
      curr = parent;
    }
  }

  return root;
}
