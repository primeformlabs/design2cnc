// De-Feature Studio — 3D CAD Stock Restoration Explorer
// Pure ES module frontend talking to crates/design2cnc/examples/defeature_server.rs

// ============================================================================
// Dynamic Three.js loader with graceful offline banner
// ============================================================================
let THREE = null;
let OrbitControls = null;
let RoomEnvironment = null;

async function loadThreeModules() {
  try {
    const [threeMod, orbitMod, envMod] = await Promise.all([
      import('three'),
      import('three/addons/controls/OrbitControls.js'),
      import('three/addons/environments/RoomEnvironment.js'),
    ]);
    THREE = threeMod;
    OrbitControls = orbitMod.OrbitControls;
    RoomEnvironment = envMod.RoomEnvironment;
    return true;
  } catch (err) {
    console.error('Failed to load Three.js modules from CDN:', err);
    const banner = document.getElementById('offlineBanner');
    const msg = document.getElementById('offlineMessage');
    if (msg) {
      msg.textContent = `3D viewport unavailable (Three.js CDN load failed: ${err.message || err}). Feature timeline and symmetry inspector remain active.`;
    }
    if (banner) banner.classList.remove('hidden');
    return false;
  }
}

// ============================================================================
// Binary Base64 Decoders (little-endian IEEE-754 Float32 & Uint32)
// ============================================================================
function base64ToArrayBuffer(b64) {
  if (!b64) return new ArrayBuffer(0);
  const binStr = atob(b64);
  const len = binStr.length;
  const bytes = new Uint8Array(len);
  for (let i = 0; i < len; i++) {
    bytes[i] = binStr.charCodeAt(i);
  }
  return bytes.buffer;
}

function decodeF32(b64) {
  if (!b64) return null;
  const buf = base64ToArrayBuffer(b64);
  return new Float32Array(buf);
}

function decodeU32(b64) {
  if (!b64) return null;
  const buf = base64ToArrayBuffer(b64);
  return new Uint32Array(buf);
}

// ============================================================================
// Formatting & Visual Helpers
// ============================================================================
const FALLBACK_PALETTE = [
  '#f59e0b', '#38bdf8', '#a78bfa', '#10b981', '#fb7185',
  '#f97316', '#22d3ee', '#c084fc', '#34d399', '#eab308',
  '#60a5fa', '#f472b6',
];

function fmtNum(n, digits = 1) {
  if (n === null || n === undefined || Number.isNaN(n)) return '—';
  return Number(n).toLocaleString(undefined, {
    minimumFractionDigits: digits,
    maximumFractionDigits: digits,
  });
}

function fmtBytes(bytes) {
  if (!bytes && bytes !== 0) return '';
  if (bytes < 1024) return `${bytes} B`;
  if (bytes < 1024 * 1024) return `${(bytes / 1024).toFixed(1)} KB`;
  return `${(bytes / (1024 * 1024)).toFixed(1)} MB`;
}

function getProcessTagClass(hint) {
  const h = (hint || '').toLowerCase();
  if (h.includes('5-axis')) return 'tag-proc-5x';
  if (h.includes('turn')) return 'tag-proc-turn';
  if (h.includes('edge')) return 'tag-proc-edge';
  return 'tag-proc';
}

function formatSymmetryBadge(f) {
  if (!f.is_symmetric || (f.instance_count || 1) <= 1) return null;
  const n = f.instance_count;
  const kind = (f.symmetry_kind || 'polar').toLowerCase();
  if (kind === 'polar') {
    const pitch = f.angular_pitch_deg ? ` · ${fmtNum(f.angular_pitch_deg, f.angular_pitch_deg % 1 === 0 ? 0 : 1)}°` : '';
    return `${n}× Polar${pitch}`;
  }
  if (kind === 'mirror') return `${n}× Mirror`;
  if (kind === 'linear') return `${n}× Linear`;
  return `${n}× Pattern`;
}

function renderSymmetryRingSvg(svgEl, feature) {
  if (!svgEl) return;
  const cx = 22;
  const cy = 22;
  const r = 14;
  const n = Math.max(1, feature.instance_count || 1);
  const kind = (feature.symmetry_kind || 'unique').toLowerCase();

  let inner = `<circle cx="${cx}" cy="${cy}" r="${r}" fill="none" stroke="rgba(167,139,250,0.28)" stroke-width="1.2" stroke-dasharray="2 2"/>`;
  inner += `<circle cx="${cx}" cy="${cy}" r="2.2" fill="#647791"/>`;

  if (!feature.is_symmetric || n <= 1) {
    inner += `<circle cx="${cx}" cy="${cy - r}" r="4" fill="#38bdf8"/>`;
  } else if (kind === 'mirror') {
    inner += `<line x1="${cx}" y1="5" x2="${cx}" y2="39" stroke="rgba(167,139,250,0.6)" stroke-width="1.2" stroke-dasharray="2 2"/>`;
    inner += `<circle cx="${cx - 10}" cy="${cy}" r="4" fill="#f59e0b"/>`;
    inner += `<circle cx="${cx + 10}" cy="${cy}" r="3.6" fill="#a78bfa"/>`;
  } else if (kind === 'linear') {
    const count = Math.min(n, 6);
    for (let i = 0; i < count; i++) {
      const x = 8 + (count > 1 ? (28 * i) / (count - 1) : 14);
      const fill = i === 0 ? '#f59e0b' : '#a78bfa';
      inner += `<circle cx="${x.toFixed(1)}" cy="${cy}" r="${i === 0 ? 3.5 : 2.6}" fill="${fill}"/>`;
    }
  } else {
    // Polar pattern
    const drawCount = Math.min(n, 24);
    for (let i = 0; i < drawCount; i++) {
      const ang = -Math.PI / 2 + (2 * Math.PI * i) / drawCount;
      const x = cx + r * Math.cos(ang);
      const y = cy + r * Math.sin(ang);
      const isProto = i === 0;
      const stroke = isProto ? 'rgba(245,158,11,0.75)' : 'rgba(167,139,250,0.35)';
      inner += `<line x1="${cx}" y1="${cy}" x2="${x.toFixed(1)}" y2="${y.toFixed(1)}" stroke="${stroke}" stroke-width="${isProto ? 1.5 : 1}"/>`;
      inner += `<circle cx="${x.toFixed(1)}" cy="${y.toFixed(1)}" r="${isProto ? 3.5 : (drawCount > 12 ? 1.9 : 2.5)}" fill="${isProto ? '#f59e0b' : '#a78bfa'}"/>`;
    }
  }

  svgEl.innerHTML = inner;
}

// ============================================================================
// Three.js 3D CAD Scene Manager
// ============================================================================
class CadViewport {
  constructor(hostEl, callbacks) {
    this.hostEl = hostEl;
    this.callbacks = callbacks || {};
    this.ready = false;

    this.scene = null;
    this.camera = null;
    this.renderer = null;
    this.controls = null;
    this.cadRoot = null;
    this.gridHelper = null;
    this.axesHelper = null;

    // Scene objects for current analysis
    this.partMesh = null;
    this.partEdges = null;
    this.stockGhostGroup = null;
    this.highlightMesh = null;
    this.fillMeshes = new Map(); // feature.id -> { mesh, wire, matSolid, matActive, bbox }

    // Picking & face lookup data
    this.partIndexedPositions = null;
    this.partIndexedNormals = null;
    this.partIndexedIndices = null;
    this.triFaceIds = null;
    this.faceToTriangles = new Map(); // face_id -> [triIdx, ...]
    this.faceToFeatureId = new Map(); // face_id -> feature.id

    // Bounds & camera framing
    this.boundsRadius = 60;
    this.camAnim = null;

    // Materials shared for part
    this.partMatStandard = null;
    this.partMatXray = null;
    this.highlightMat = null;

    // Display options
    this.opts = {
      showStockGhost: true,
      showCadEdges: true,
      colorByFeature: false,
      xrayPart: false,
      highlightScope: 'all', // 'all' | 'prototype'
    };

    // Pointer interaction for picking
    this.raycaster = null;
    this.pointerDownPos = null;
    this.rafId = null;
    this.clock = null;
    this.activePulseTargets = [];
  }

  init() {
    if (!THREE || !OrbitControls) return false;
    const width = this.hostEl.clientWidth || 800;
    const height = this.hostEl.clientHeight || 600;

    this.scene = new THREE.Scene();

    this.camera = new THREE.PerspectiveCamera(38, width / height, 0.1, 20000);
    this.camera.position.set(140, 110, 150);

    this.renderer = new THREE.WebGLRenderer({
      antialias: true,
      alpha: true,
      powerPreference: 'high-performance',
    });
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
    this.renderer.setSize(width, height);
    this.renderer.toneMapping = THREE.ACESFilmicToneMapping;
    this.renderer.toneMappingExposure = 1.12;
    this.renderer.outputColorSpace = THREE.SRGBColorSpace;
    this.hostEl.innerHTML = '';
    this.hostEl.appendChild(this.renderer.domElement);

    // Procedural metallic studio environment (zero external HDRI)
    if (RoomEnvironment) {
      const pmrem = new THREE.PMREMGenerator(this.renderer);
      const envTex = pmrem.fromScene(new RoomEnvironment(), 0.04).texture;
      this.scene.environment = envTex;
      pmrem.dispose();
    }

    // Crisp 3-point CAD studio lighting
    const hemi = new THREE.HemisphereLight(0xdbeafe, 0x1e293b, 0.65);
    this.scene.add(hemi);

    const keyLight = new THREE.DirectionalLight(0xffffff, 1.45);
    keyLight.position.set(160, 240, 180);
    this.scene.add(keyLight);

    const rimLight = new THREE.DirectionalLight(0x7dd3fc, 0.8);
    rimLight.position.set(-180, 110, -140);
    this.scene.add(rimLight);

    const fillLight = new THREE.DirectionalLight(0xfde68a, 0.35);
    fillLight.position.set(80, -120, 120);
    this.scene.add(fillLight);

    // CAD root rotated so Z-up CAD models sit naturally upright on Three.js Y-up XZ grid
    this.cadRoot = new THREE.Group();
    this.cadRoot.rotation.x = -Math.PI / 2;
    this.scene.add(this.cadRoot);

    // OrbitControls
    this.controls = new OrbitControls(this.camera, this.renderer.domElement);
    this.controls.enableDamping = true;
    this.controls.dampingFactor = 0.075;
    this.controls.rotateSpeed = 0.85;
    this.controls.zoomSpeed = 1.1;
    this.controls.panSpeed = 0.85;

    // Shared materials
    this.partMatStandard = new THREE.MeshStandardMaterial({
      color: 0xd0dae6,
      metalness: 0.68,
      roughness: 0.28,
      vertexColors: false,
      side: THREE.DoubleSide,
    });

    this.partMatXray = new THREE.MeshPhysicalMaterial({
      color: 0x94a3b8,
      metalness: 0.15,
      roughness: 0.18,
      transparent: true,
      opacity: 0.22,
      depthWrite: false,
      vertexColors: false,
      side: THREE.DoubleSide,
    });

    this.highlightMat = new THREE.MeshStandardMaterial({
      color: 0x38bdf8,
      emissive: 0x0284c7,
      emissiveIntensity: 0.65,
      metalness: 0.25,
      roughness: 0.3,
      transparent: true,
      opacity: 0.78,
      polygonOffset: true,
      polygonOffsetFactor: -2,
      polygonOffsetUnits: -2,
      side: THREE.DoubleSide,
    });

    this.raycaster = new THREE.Raycaster();
    this.clock = new THREE.Clock();

    // Events
    const ro = new ResizeObserver(() => this.resize());
    ro.observe(this.hostEl);

    const dom = this.renderer.domElement;
    dom.addEventListener('pointerdown', (e) => {
      this.pointerDownPos = { x: e.clientX, y: e.clientY };
    });
    dom.addEventListener('pointerup', (e) => {
      if (!this.pointerDownPos) return;
      const dx = e.clientX - this.pointerDownPos.x;
      const dy = e.clientY - this.pointerDownPos.y;
      this.pointerDownPos = null;
      if (Math.hypot(dx, dy) < 5 && e.button === 0) {
        this.handleClickPick(e);
      }
    });

    this.ready = true;
    this.animate();
    return true;
  }

  resize() {
    if (!this.ready) return;
    const w = this.hostEl.clientWidth || 1;
    const h = this.hostEl.clientHeight || 1;
    this.camera.aspect = w / h;
    this.camera.updateProjectionMatrix();
    this.renderer.setSize(w, h);
  }

  clearSceneObjects() {
    if (!this.ready) return;

    const disposeObj = (obj) => {
      if (!obj) return;
      obj.traverse((child) => {
        if (child.geometry) child.geometry.dispose();
        if (child.material) {
          if (Array.isArray(child.material)) child.material.forEach((m) => m.dispose());
          else if (
            child.material !== this.partMatStandard &&
            child.material !== this.partMatXray &&
            child.material !== this.highlightMat
          ) {
            child.material.dispose();
          }
        }
      });
    };

    if (this.partMesh) {
      this.cadRoot.remove(this.partMesh);
      disposeObj(this.partMesh);
      this.partMesh = null;
    }
    if (this.partEdges) {
      this.cadRoot.remove(this.partEdges);
      disposeObj(this.partEdges);
      this.partEdges = null;
    }
    if (this.stockGhostGroup) {
      this.cadRoot.remove(this.stockGhostGroup);
      disposeObj(this.stockGhostGroup);
      this.stockGhostGroup = null;
    }
    if (this.highlightMesh) {
      this.cadRoot.remove(this.highlightMesh);
      this.highlightMesh.geometry.dispose();
      this.highlightMesh = null;
    }
    for (const entry of this.fillMeshes.values()) {
      this.cadRoot.remove(entry.group);
      disposeObj(entry.group);
    }
    this.fillMeshes.clear();

    if (this.gridHelper) {
      this.scene.remove(this.gridHelper);
      disposeObj(this.gridHelper);
      this.gridHelper = null;
    }
    if (this.axesHelper) {
      this.scene.remove(this.axesHelper);
      disposeObj(this.axesHelper);
      this.axesHelper = null;
    }

    this.faceToTriangles.clear();
    this.faceToFeatureId.clear();
    this.partIndexedPositions = null;
    this.partIndexedNormals = null;
    this.partIndexedIndices = null;
    this.triFaceIds = null;
    this.activePulseTargets = [];
  }

  loadAnalysis(data) {
    if (!this.ready) return;
    this.clearSceneObjects();

    // 1. Build face -> feature color lookup
    const faceColorMap = new Map();
    for (let i = 0; i < data.features.length; i++) {
      const f = data.features[i];
      const hex = f.color_hex || FALLBACK_PALETTE[i % FALLBACK_PALETTE.length];
      const col = new THREE.Color(hex);
      for (const fid of (f.face_ids || [])) {
        faceColorMap.set(fid, col);
        this.faceToFeatureId.set(fid, f.id);
      }
    }

    // 2. Decode and build high-res STEP CAD part mesh
    const pm = data.part_mesh;
    if (pm && pm.positions_f32_b64 && pm.indices_u32_b64) {
      const rawPos = decodeF32(pm.positions_f32_b64);
      const rawNorm = pm.normals_f32_b64 ? decodeF32(pm.normals_f32_b64) : null;
      const rawIdx = decodeU32(pm.indices_u32_b64);
      const triFaceIds = pm.tri_face_ids_u32_b64 ? decodeU32(pm.tri_face_ids_u32_b64) : null;

      this.partIndexedPositions = rawPos;
      this.partIndexedNormals = rawNorm;
      this.partIndexedIndices = rawIdx;
      this.triFaceIds = triFaceIds;

      const triCount = Math.floor(rawIdx.length / 3);

      // Build face_id -> triangle indices map
      if (triFaceIds) {
        for (let t = 0; t < triCount; t++) {
          const fid = triFaceIds[t];
          let arr = this.faceToTriangles.get(fid);
          if (!arr) {
            arr = [];
            this.faceToTriangles.set(fid, arr);
          }
          arr.push(t);
        }
      }

      // Build crisp non-indexed part geometry so per-face coloring has zero seam bleeding
      const expPos = new Float32Array(triCount * 9);
      const hasValidNorm = rawNorm && rawNorm.length === rawPos.length;
      const expNorm = hasValidNorm ? new Float32Array(triCount * 9) : null;
      const expCol = new Float32Array(triCount * 9);
      const defaultCol = new THREE.Color(0x9aa8ba);

      for (let t = 0; t < triCount; t++) {
        const fid = triFaceIds ? triFaceIds[t] : -1;
        const c = faceColorMap.get(fid) || defaultCol;
        for (let k = 0; k < 3; k++) {
          const vi = rawIdx[t * 3 + k];
          const dst = (t * 3 + k) * 3;
          const src = vi * 3;
          expPos[dst] = rawPos[src];
          expPos[dst + 1] = rawPos[src + 1];
          expPos[dst + 2] = rawPos[src + 2];
          if (expNorm && rawNorm) {
            expNorm[dst] = rawNorm[src];
            expNorm[dst + 1] = rawNorm[src + 1];
            expNorm[dst + 2] = rawNorm[src + 2];
          }
          expCol[dst] = c.r;
          expCol[dst + 1] = c.g;
          expCol[dst + 2] = c.b;
        }
      }

      const partGeo = new THREE.BufferGeometry();
      partGeo.setAttribute('position', new THREE.BufferAttribute(expPos, 3));
      if (expNorm) {
        partGeo.setAttribute('normal', new THREE.BufferAttribute(expNorm, 3));
      } else {
        partGeo.computeVertexNormals();
      }
      partGeo.setAttribute('color', new THREE.BufferAttribute(expCol, 3));
      partGeo.computeBoundingBox();
      partGeo.computeBoundingSphere();

      this.partMesh = new THREE.Mesh(partGeo, this.partMatStandard);
      this.partMesh.renderOrder = 1;
      this.cadRoot.add(this.partMesh);

      // 3. CAD Crease Edges (backend-provided or EdgesGeometry fallback)
      if (pm.edges_f32_b64) {
        const edgeArr = decodeF32(pm.edges_f32_b64);
        if (edgeArr && edgeArr.length >= 6) {
          const edgeGeo = new THREE.BufferGeometry();
          edgeGeo.setAttribute('position', new THREE.BufferAttribute(edgeArr, 3));
          const edgeMat = new THREE.LineBasicMaterial({
            color: 0x0b1220,
            transparent: true,
            opacity: 0.72,
          });
          this.partEdges = new THREE.LineSegments(edgeGeo, edgeMat);
          this.partEdges.renderOrder = 2;
          this.cadRoot.add(this.partEdges);
        }
      } else {
        const fallbackGeo = new THREE.EdgesGeometry(partGeo, 24);
        const edgeMat = new THREE.LineBasicMaterial({
          color: 0x0f172a,
          transparent: true,
          opacity: 0.55,
        });
        this.partEdges = new THREE.LineSegments(fallbackGeo, edgeMat);
        this.partEdges.renderOrder = 2;
        this.cadRoot.add(this.partEdges);
      }
    }

    // 4. Build Solid Stock Ghost (Cylinder or Block)
    if (data.stock) {
      this.buildStockGhost(data.stock);
    }

    // 5. Build per-feature 3D volumetric delta-fill meshes
    for (let i = 0; i < data.features.length; i++) {
      const f = data.features[i];
      if (!f.fill_mesh || !f.fill_mesh.positions_f32_b64 || !f.fill_mesh.indices_u32_b64) continue;
      const pos = decodeF32(f.fill_mesh.positions_f32_b64);
      const norm = f.fill_mesh.normals_f32_b64 ? decodeF32(f.fill_mesh.normals_f32_b64) : null;
      const idx = decodeU32(f.fill_mesh.indices_u32_b64);
      if (!pos || !idx || idx.length === 0) continue;

      const geo = new THREE.BufferGeometry();
      geo.setAttribute('position', new THREE.BufferAttribute(pos, 3));
      if (norm && norm.length === pos.length) {
        geo.setAttribute('normal', new THREE.BufferAttribute(norm, 3));
      } else {
        geo.computeVertexNormals();
      }
      geo.setIndex(new THREE.BufferAttribute(idx, 1));
      geo.computeBoundingBox();

      // Solid raw-billet steel material (previously suppressed or uncut stock)
      const matBillet = new THREE.MeshStandardMaterial({
        color: 0x62748b,
        metalness: 0.58,
        roughness: 0.44,
        side: THREE.DoubleSide,
        polygonOffset: true,
        polygonOffsetFactor: 1,
        polygonOffsetUnits: 1,
      });

      // Glowing active fill material (De-Feature: amber, Machine: cyan)
      const matActiveAmber = new THREE.MeshPhysicalMaterial({
        color: 0xf59e0b,
        emissive: 0xd97706,
        emissiveIntensity: 0.42,
        metalness: 0.15,
        roughness: 0.25,
        transparent: true,
        opacity: 0.78,
        side: THREE.DoubleSide,
      });

      const matActiveCyan = new THREE.MeshPhysicalMaterial({
        color: 0x38bdf8,
        emissive: 0x0284c7,
        emissiveIntensity: 0.48,
        metalness: 0.12,
        roughness: 0.22,
        transparent: true,
        opacity: 0.52,
        depthWrite: false,
        side: THREE.DoubleSide,
      });

      const mesh = new THREE.Mesh(geo, matBillet);
      mesh.renderOrder = 3;

      // Crisp contour lines for active step readability
      const edgeGeo = new THREE.EdgesGeometry(geo, 32);
      const wireMat = new THREE.LineBasicMaterial({
        color: 0xfde68a,
        transparent: true,
        opacity: 0.45,
      });
      const wire = new THREE.LineSegments(edgeGeo, wireMat);
      wire.visible = false;
      wire.renderOrder = 4;

      const group = new THREE.Group();
      group.add(mesh);
      group.add(wire);
      group.visible = false;
      this.cadRoot.add(group);

      this.fillMeshes.set(f.id, {
        group,
        mesh,
        wire,
        wireMat,
        matBillet,
        matActiveAmber,
        matActiveCyan,
        bbox: geo.boundingBox ? geo.boundingBox.clone() : null,
      });
    }

    // 6. Compute framing & engineering floor grid
    this.setupGridAndFraming(data);
    this.applyDisplayOptions();
    this.setCameraPreset('iso', false);
  }

  buildStockGhost(stock) {
    const group = new THREE.Group();
    const dims = stock.dimensions_mm || { x: 100, y: 100, z: 50 };
    const center = stock.center_mm || [0, 0, 0];

    let geom;
    if ((stock.form || '').toLowerCase() === 'cylinder') {
      const r = stock.radius_mm || (stock.diameter_mm ? stock.diameter_mm / 2 : Math.max(dims.x, dims.y) / 2);
      const h = stock.height_mm || dims.z;
      geom = new THREE.CylinderGeometry(r, r, h, 64, 1, false);
      // CylinderGeometry is along Y; rotate to CAD Z axis
      geom.rotateX(Math.PI / 2);
    } else {
      geom = new THREE.BoxGeometry(dims.x, dims.y, dims.z);
    }

    const ghostMat = new THREE.MeshBasicMaterial({
      color: 0x38bdf8,
      transparent: true,
      opacity: 0.045,
      depthWrite: false,
      side: THREE.DoubleSide,
    });
    const ghostMesh = new THREE.Mesh(geom, ghostMat);
    ghostMesh.position.set(center[0], center[1], center[2]);
    group.add(ghostMesh);

    const edges = new THREE.EdgesGeometry(geom, 18);
    const lineMat = new THREE.LineBasicMaterial({
      color: 0x38bdf8,
      transparent: true,
      opacity: 0.36,
    });
    const wireframe = new THREE.LineSegments(edges, lineMat);
    wireframe.position.set(center[0], center[1], center[2]);
    group.add(wireframe);

    // For cylinders, add subtle mid-ring & axis line for instant CAD clarity
    if ((stock.form || '').toLowerCase() === 'cylinder') {
      const h = stock.height_mm || dims.z;
      const axisGeo = new THREE.BufferGeometry().setFromPoints([
        new THREE.Vector3(center[0], center[1], center[2] - h * 0.62),
        new THREE.Vector3(center[0], center[1], center[2] + h * 0.62),
      ]);
      const axisMat = new THREE.LineDashedMaterial({
        color: 0xa78bfa,
        dashSize: Math.max(2, h * 0.04),
        gapSize: Math.max(1.5, h * 0.025),
        transparent: true,
        opacity: 0.45,
      });
      const axisLine = new THREE.Line(axisGeo, axisMat);
      axisLine.computeLineDistances();
      group.add(axisLine);
    }

    this.stockGhostGroup = group;
    this.cadRoot.add(group);
  }

  setupGridAndFraming(data) {
    const stockBbox = data.stock?.bbox_mm || data.part_mesh?.bbox_mm;
    let minZ = -25;
    let span = 120;
    if (stockBbox && stockBbox.min && stockBbox.max) {
      const dx = stockBbox.max[0] - stockBbox.min[0];
      const dy = stockBbox.max[1] - stockBbox.min[1];
      const dz = stockBbox.max[2] - stockBbox.min[2];
      span = Math.max(dx, dy, dz, 20);
      minZ = stockBbox.min[2];
    }
    this.boundsRadius = span * 0.62;

    const gridSize = Math.ceil((span * 2.4) / 20) * 20;
    const divisions = 24;
    this.gridHelper = new THREE.GridHelper(gridSize, divisions, 0x2a3b57, 0x162033);
    // Floor sits right below stock bottom (CAD Z -> Three Y)
    this.gridHelper.position.y = minZ - Math.max(1.5, span * 0.015);
    this.scene.add(this.gridHelper);

    const axesLen = Math.max(12, span * 0.22);
    this.axesHelper = new THREE.AxesHelper(axesLen);
    this.axesHelper.position.set(-gridSize * 0.44, this.gridHelper.position.y + 0.15, gridSize * 0.44);
    this.scene.add(this.axesHelper);

    this.camera.near = Math.max(0.05, span * 0.002);
    this.camera.far = Math.max(5000, span * 40);
    this.camera.updateProjectionMatrix();
  }

  applyDisplayOptions() {
    if (!this.ready) return;
    if (this.stockGhostGroup) {
      this.stockGhostGroup.visible = this.opts.showStockGhost;
    }
    if (this.partEdges) {
      this.partEdges.visible = this.opts.showCadEdges;
      if (this.partEdges.material) {
        this.partEdges.material.opacity = this.opts.xrayPart ? 0.34 : 0.72;
      }
    }
    if (this.partMesh) {
      const mat = this.opts.xrayPart ? this.partMatXray : this.partMatStandard;
      mat.vertexColors = this.opts.colorByFeature;
      mat.color.setHex(
        this.opts.colorByFeature
          ? 0xffffff
          : (this.opts.xrayPart ? 0x94a3b8 : 0xd0dae6)
      );
      mat.needsUpdate = true;
      this.partMesh.material = mat;
    }
  }

  /**
   * Updates visibility and material of every feature's 3D delta-fill mesh
   * according to mode ('defeature' | 'machine'), current step (0..K), and optional isolate feature id.
   */
  updateTimelineVisuals(features, mode, step, isolatedFeatureId) {
    if (!this.ready) return;
    this.activePulseTargets = [];
    const K = features.length;

    if (isolatedFeatureId) {
      for (const f of features) {
        const entry = this.fillMeshes.get(f.id);
        if (!entry) continue;
        if (f.id === isolatedFeatureId) {
          entry.group.visible = true;
          entry.mesh.material = mode === 'machine' ? entry.matActiveCyan : entry.matActiveAmber;
          entry.wire.visible = true;
          entry.wireMat.color.setHex(mode === 'machine' ? 0x7dd3fc : 0xfde68a);
          this.activePulseTargets.push(entry.mesh.material);
        } else {
          entry.group.visible = false;
        }
      }
      return;
    }

    if (mode === 'defeature') {
      // features[0..K-1] ordered finest -> coarsest
      // step = 0: finished part (no fills)
      // step = k: features[0..k-2] solid billet; features[k-1] glowing amber
      for (let i = 0; i < K; i++) {
        const f = features[i];
        const entry = this.fillMeshes.get(f.id);
        if (!entry) continue;
        const orderIdx = i + 1;
        if (orderIdx < step) {
          entry.group.visible = true;
          entry.mesh.material = entry.matBillet;
          entry.wire.visible = false;
        } else if (orderIdx === step) {
          entry.group.visible = true;
          entry.mesh.material = entry.matActiveAmber;
          entry.wire.visible = true;
          entry.wireMat.color.setHex(0xfde68a);
          this.activePulseTargets.push(entry.matActiveAmber);
        } else {
          entry.group.visible = false;
        }
      }
    } else {
      // Machine mode (exact inverse: Stock -> Part)
      // Op 1 = features[K-1] (coarsest), Op K = features[0] (finest)
      // step = 0: raw 100% solid stock (all fills solid billet)
      // step = s (1..K):
      //   - Ops 1..s-1 already machined away (hidden)
      //   - Op s currently being cut (glowing translucent cyan)
      //   - Ops s+1..K not yet cut (solid billet)
      for (let i = 0; i < K; i++) {
        const f = features[i];
        const entry = this.fillMeshes.get(f.id);
        if (!entry) continue;
        const opNumber = K - i; // coarsest = 1, finest = K
        if (step === 0 || opNumber > step) {
          entry.group.visible = true;
          entry.mesh.material = entry.matBillet;
          entry.wire.visible = false;
        } else if (opNumber === step) {
          entry.group.visible = true;
          entry.mesh.material = entry.matActiveCyan;
          entry.wire.visible = true;
          entry.wireMat.color.setHex(0x7dd3fc);
          this.activePulseTargets.push(entry.matActiveCyan);
        } else {
          entry.group.visible = false;
        }
      }
    }
  }

  /**
   * Highlights CAD faces on the part for a hovered or selected feature,
   * respecting 'prototype' vs 'all' symmetry scope.
   */
  setHighlightedFeature(feature, scopeOverride = null) {
    if (!this.ready) return;

    if (this.highlightMesh) {
      this.cadRoot.remove(this.highlightMesh);
      this.highlightMesh.geometry.dispose();
      this.highlightMesh = null;
    }

    if (!feature || !this.partIndexedPositions || !this.partIndexedIndices) return;

    const scope = scopeOverride || this.opts.highlightScope;
    const useProto =
      scope === 'prototype' &&
      feature.is_symmetric &&
      Array.isArray(feature.prototype_face_ids) &&
      feature.prototype_face_ids.length > 0;

    const faceList = useProto ? feature.prototype_face_ids : (feature.face_ids || []);
    if (!faceList.length) return;

    const triIndices = [];
    for (const fid of faceList) {
      const tris = this.faceToTriangles.get(fid);
      if (!tris) continue;
      for (let i = 0; i < tris.length; i++) {
        const t = tris[i];
        triIndices.push(
          this.partIndexedIndices[t * 3],
          this.partIndexedIndices[t * 3 + 1],
          this.partIndexedIndices[t * 3 + 2]
        );
      }
    }
    if (triIndices.length === 0) return;

    const geo = new THREE.BufferGeometry();
    geo.setAttribute('position', new THREE.BufferAttribute(this.partIndexedPositions, 3));
    if (this.partIndexedNormals) {
      geo.setAttribute('normal', new THREE.BufferAttribute(this.partIndexedNormals, 3));
    }
    geo.setIndex(new THREE.BufferAttribute(new Uint32Array(triIndices), 1));

    // Tint highlight amber for single prototype, cyan/violet for all N× instances
    if (useProto) {
      this.highlightMat.color.setHex(0xf59e0b);
      this.highlightMat.emissive.setHex(0xb45309);
    } else {
      this.highlightMat.color.setHex(0x38bdf8);
      this.highlightMat.emissive.setHex(0x0369a1);
    }

    this.highlightMesh = new THREE.Mesh(geo, this.highlightMat);
    this.highlightMesh.renderOrder = 5;
    this.cadRoot.add(this.highlightMesh);
  }

  setCameraPreset(preset, animate = true) {
    if (!this.ready) return;
    const d = this.boundsRadius * 2.85;
    let targetPos;
    switch (preset) {
      case 'top':
        targetPos = new THREE.Vector3(0, d * 1.15, 0.01);
        break;
      case 'front':
        targetPos = new THREE.Vector3(0, d * 0.08, d * 1.1);
        break;
      case 'side':
        targetPos = new THREE.Vector3(d * 1.1, d * 0.08, 0);
        break;
      case 'iso':
      case 'reset':
      default:
        targetPos = new THREE.Vector3(d * 0.82, d * 0.64, d * 0.88);
        break;
    }
    const targetLook = new THREE.Vector3(0, 0, 0);

    if (!animate) {
      this.camera.position.copy(targetPos);
      this.controls.target.copy(targetLook);
      this.controls.update();
      this.camAnim = null;
      return;
    }

    this.camAnim = {
      startPos: this.camera.position.clone(),
      endPos: targetPos,
      startLook: this.controls.target.clone(),
      endLook: targetLook,
      t: 0,
      duration: 0.42,
    };
  }

  focusFeature(feature) {
    if (!this.ready || !feature) return;
    // Transform CAD centroid (x, y, z) -> Three.js (x, z, -y) because cadRoot.rotation.x = -PI/2
    const c = feature.centroid_mm || [0, 0, 0];
    const look = new THREE.Vector3(c[0], c[2], -c[1]);

    let span = this.boundsRadius * 0.9;
    if (feature.bbox_mm && feature.bbox_mm.min && feature.bbox_mm.max) {
      const dx = feature.bbox_mm.max[0] - feature.bbox_mm.min[0];
      const dy = feature.bbox_mm.max[1] - feature.bbox_mm.min[1];
      const dz = feature.bbox_mm.max[2] - feature.bbox_mm.min[2];
      span = Math.max(Math.hypot(dx, dy, dz) * 1.25, this.boundsRadius * 0.55);
    }

    const dir = this.camera.position.clone().sub(this.controls.target).normalize();
    if (dir.lengthSq() < 0.01) dir.set(0.65, 0.5, 0.65).normalize();
    const endPos = look.clone().addScaledVector(dir, span);

    this.camAnim = {
      startPos: this.camera.position.clone(),
      endPos,
      startLook: this.controls.target.clone(),
      endLook: look,
      t: 0,
      duration: 0.45,
    };
  }

  handleClickPick(event) {
    if (!this.ready || !this.partMesh || !this.triFaceIds) return;
    const rect = this.renderer.domElement.getBoundingClientRect();
    const ndc = new THREE.Vector2(
      ((event.clientX - rect.left) / rect.width) * 2 - 1,
      -((event.clientY - rect.top) / rect.height) * 2 + 1
    );
    this.raycaster.setFromCamera(ndc, this.camera);
    const hits = this.raycaster.intersectObject(this.partMesh, false);
    if (hits.length > 0 && hits[0].faceIndex !== undefined) {
      const fid = this.triFaceIds[hits[0].faceIndex];
      const featId = this.faceToFeatureId.get(fid);
      if (featId && this.callbacks.onPickFeature) {
        this.callbacks.onPickFeature(featId);
      }
    }
  }

  animate() {
    this.rafId = requestAnimationFrame(() => this.animate());
    const dt = Math.min(this.clock.getDelta(), 0.1);
    const elapsed = this.clock.elapsedTime;

    if (this.camAnim) {
      this.camAnim.t += dt / this.camAnim.duration;
      const u = Math.min(1, this.camAnim.t);
      const ease = 1 - Math.pow(1 - u, 3);
      this.camera.position.lerpVectors(this.camAnim.startPos, this.camAnim.endPos, ease);
      this.controls.target.lerpVectors(this.camAnim.startLook, this.camAnim.endLook, ease);
      if (u >= 1) this.camAnim = null;
    }

    // Subtle living pulse on active step delta-fill glow
    if (this.activePulseTargets.length > 0) {
      const pulse = 0.34 + 0.16 * Math.sin(elapsed * 4.2);
      for (const mat of this.activePulseTargets) {
        mat.emissiveIntensity = pulse;
      }
    }

    this.controls.update();
    this.renderer.render(this.scene, this.camera);
  }
}

// ============================================================================
// Application State & Controller
// ============================================================================
const state = {
  samples: [],
  activeSampleId: null,
  uploadedFile: null, // { name, buffer } when user uploads local STEP
  stockForm: 'auto', // 'auto' | 'cylinder' | 'block'
  analysis: null,

  mode: 'defeature', // 'defeature' | 'machine'
  step: 0, // 0..K
  selectedFeatureId: null,
  hoveredFeatureId: null,
  isolatedFeatureId: null,
  highlightScope: 'all', // 'all' | 'prototype'

  playing: false,
  playTimer: null,
  playIntervalMs: 1200,

  activeAbort: null,
  requestSeq: 0,
  loadingTimer: null,
  loadingStartMs: 0,
};

let viewport = null;

// DOM refs
const els = {
  sampleSelect: document.getElementById('sampleSelect'),
  openStepBtn: document.getElementById('openStepBtn'),
  stepFileInput: document.getElementById('stepFileInput'),
  stockFormToggle: document.getElementById('stockFormToggle'),
  symmetryRatioText: document.getElementById('symmetryRatioText'),
  partVolPct: document.getElementById('partVolPct'),
  restoredVolPct: document.getElementById('restoredVolPct'),
  meterBarPart: document.getElementById('meterBarPart'),
  meterBarFilled: document.getElementById('meterBarFilled'),
  meterBarActive: document.getElementById('meterBarActive'),

  modeToggle: document.getElementById('modeToggle'),
  featureCountLabel: document.getElementById('featureCountLabel'),
  orderHintLabel: document.getElementById('orderHintLabel'),
  stepResetStateBtn: document.getElementById('stepResetStateBtn'),
  featureList: document.getElementById('featureList'),

  viewportCanvasHost: document.getElementById('viewportCanvasHost'),
  loadingOverlay: document.getElementById('loadingOverlay'),
  loadingTitle: document.getElementById('loadingTitle'),
  loadingSubtitle: document.getElementById('loadingSubtitle'),
  errorOverlay: document.getElementById('errorOverlay'),
  errorMessage: document.getElementById('errorMessage'),
  retryBtn: document.getElementById('retryBtn'),
  dropOverlay: document.getElementById('dropOverlay'),
  dismissOfflineBtn: document.getElementById('dismissOfflineBtn'),

  stockKindBadge: document.getElementById('stockKindBadge'),
  hudPartName: document.getElementById('hudPartName'),
  hudPartMeta: document.getElementById('hudPartMeta'),
  hudStepBanner: document.getElementById('hudStepBanner'),
  hudStepLabel: document.getElementById('hudStepLabel'),

  toggleStockGhost: document.getElementById('toggleStockGhost'),
  toggleCadEdges: document.getElementById('toggleCadEdges'),
  toggleColorByFeature: document.getElementById('toggleColorByFeature'),
  toggleXray: document.getElementById('toggleXray'),
  toggleHighlightScope: document.getElementById('toggleHighlightScope'),
  highlightScopeLabel: document.getElementById('highlightScopeLabel'),

  legendActiveLabel: document.getElementById('legendActiveLabel'),
  legendFilledLabel: document.getElementById('legendFilledLabel'),

  prevStepBtn: document.getElementById('prevStepBtn'),
  playPauseBtn: document.getElementById('playPauseBtn'),
  playIcon: document.getElementById('playIcon'),
  pauseIcon: document.getElementById('pauseIcon'),
  nextStepBtn: document.getElementById('nextStepBtn'),
  tlStepCounter: document.getElementById('tlStepCounter'),
  tlStepName: document.getElementById('tlStepName'),
  tlStepPct: document.getElementById('tlStepPct'),
  timelineSlider: document.getElementById('timelineSlider'),
  sliderTicks: document.getElementById('sliderTicks'),
  playSpeedSelect: document.getElementById('playSpeedSelect'),

  inspectorEmpty: document.getElementById('inspectorEmpty'),
  inspectorContent: document.getElementById('inspectorContent'),
  inspStepBadge: document.getElementById('inspStepBadge'),
  inspCategoryBadge: document.getElementById('inspCategoryBadge'),
  inspProcessBadge: document.getElementById('inspProcessBadge'),
  inspName: document.getElementById('inspName'),
  inspDesc: document.getElementById('inspDesc'),
  inspSymSvg: document.getElementById('inspSymSvg'),
  inspSymCount: document.getElementById('inspSymCount'),
  inspSymKind: document.getElementById('inspSymKind'),
  inspSymDetail: document.getElementById('inspSymDetail'),
  inspProtoFaces: document.getElementById('inspProtoFaces'),
  inspTotalFaces: document.getElementById('inspTotalFaces'),
  inspCompression: document.getElementById('inspCompression'),
  inspSymToggleWrap: document.getElementById('inspSymToggleWrap'),
  inspHighlightScope: document.getElementById('inspHighlightScope'),
  inspVolCm3: document.getElementById('inspVolCm3'),
  inspVolMm3: document.getElementById('inspVolMm3'),
  inspVolPct: document.getElementById('inspVolPct'),
  inspCumPct: document.getElementById('inspCumPct'),
  isolatePulseBtn: document.getElementById('isolatePulseBtn'),
  isolatePulseLabel: document.getElementById('isolatePulseLabel'),
  jumpToFeatureBtn: document.getElementById('jumpToFeatureBtn'),
  focusFeatureBtn: document.getElementById('focusFeatureBtn'),

  telStockForm: document.getElementById('telStockForm'),
  telStockDims: document.getElementById('telStockDims'),
  telPartBbox: document.getElementById('telPartBbox'),
  telPartVol: document.getElementById('telPartVol'),
  telStockVol: document.getElementById('telStockVol'),
  telDeltaVol: document.getElementById('telDeltaVol'),
  telBuyToFly: document.getElementById('telBuyToFly'),
  telFaces: document.getElementById('telFaces'),
  telSymmetries: document.getElementById('telSymmetries'),
  telElapsed: document.getElementById('telElapsed'),
};

// ============================================================================
// Ordered Sequence Helpers (De-Feature vs Machine)
// ============================================================================
function getOrderedFeatures() {
  if (!state.analysis || !Array.isArray(state.analysis.features)) return [];
  const base = state.analysis.features;
  return state.mode === 'defeature' ? base : [...base].reverse();
}

function getFeatureById(id) {
  if (!state.analysis || !id) return null;
  return state.analysis.features.find((f) => f.id === id) || null;
}

function getStepForFeature(featureId) {
  const ordered = getOrderedFeatures();
  const idx = ordered.findIndex((f) => f.id === featureId);
  return idx >= 0 ? idx + 1 : 0;
}

function getCurrentStockPct() {
  if (!state.analysis) return 0;
  const features = state.analysis.features;
  const K = features.length;
  const partPct = state.analysis.summary?.part_volume_pct ?? 0;

  if (K === 0) return state.mode === 'defeature' ? partPct : 100.0;

  if (state.mode === 'defeature') {
    if (state.step === 0) return partPct;
    const f = features[Math.min(state.step, K) - 1];
    return f ? f.cumulative_stock_pct : 100.0;
  } else {
    // Machine mode: step 0 = 100%, step s = remaining stock after cutting Op 1..s
    if (state.step === 0) return 100.0;
    if (state.step >= K) return partPct;
    // Op 1..s corresponds to features[K-1 .. K-s], so uncut features are features[0 .. K-1-s]
    const lastUncutIdx = K - 1 - state.step;
    return lastUncutIdx >= 0 ? features[lastUncutIdx].cumulative_stock_pct : partPct;
  }
}

// ============================================================================
// API Calls
// ============================================================================
function showLoading(title, subtitle) {
  els.errorOverlay.classList.add('hidden');
  els.loadingTitle.textContent = title || 'Analyzing STEP Geometry…';
  const baseSub = subtitle || 'Recognizing symmetry patterns & computing volumetric delta fills';
  els.loadingSubtitle.textContent = baseSub;
  els.loadingOverlay.classList.remove('hidden');

  if (state.loadingTimer) clearInterval(state.loadingTimer);
  state.loadingStartMs = performance.now();
  state.loadingTimer = setInterval(() => {
    const sec = ((performance.now() - state.loadingStartMs) / 1000).toFixed(1);
    els.loadingSubtitle.textContent = `${baseSub} (${sec}s)`;
  }, 200);
}

function hideLoading() {
  if (state.loadingTimer) {
    clearInterval(state.loadingTimer);
    state.loadingTimer = null;
  }
  els.loadingOverlay.classList.add('hidden');
}

function showError(msg) {
  hideLoading();
  els.errorMessage.textContent = msg || 'Unknown error occurred.';
  els.errorOverlay.classList.remove('hidden');
}

async function fetchSamples() {
  try {
    const res = await fetch('/api/samples');
    if (!res.ok) throw new Error(`HTTP ${res.status}`);
    const data = await res.json();
    state.samples = data.samples || [];

    els.sampleSelect.innerHTML = '';
    if (state.samples.length === 0) {
      const opt = document.createElement('option');
      opt.value = '';
      opt.textContent = 'No bundled samples — drop a STEP file';
      els.sampleSelect.appendChild(opt);
      return;
    }

    for (const s of state.samples) {
      const opt = document.createElement('option');
      opt.value = s.id;
      const sizeText = s.size_bytes ? ` (${fmtBytes(s.size_bytes)})` : '';
      opt.textContent = `${s.name || s.filename}${sizeText}`;
      els.sampleSelect.appendChild(opt);
    }

    const defaultId = data.default_sample_id || state.samples[0].id;
    els.sampleSelect.value = defaultId;
    state.activeSampleId = defaultId;
    await analyzeSample(defaultId);
  } catch (err) {
    console.error('Failed to load /api/samples:', err);
    els.sampleSelect.innerHTML = '<option value="">Server unavailable</option>';
    showError(`Could not connect to De-Feature backend (${err.message}). Make sure defeature_server is running.`);
  }
}

async function analyzeSample(sampleId) {
  if (!sampleId) return;
  stopPlayback();
  if (state.activeAbort) state.activeAbort.abort();
  const controller = new AbortController();
  state.activeAbort = controller;
  const seq = ++state.requestSeq;

  state.uploadedFile = null;
  state.activeSampleId = sampleId;

  const sampleMeta = state.samples.find((s) => s.id === sampleId);
  const largeHint = sampleMeta && sampleMeta.size_bytes > 5 * 1024 * 1024
    ? ` (${fmtBytes(sampleMeta.size_bytes)} — cached after first parse)`
    : '';
  showLoading(
    `Analyzing ${sampleMeta?.name || sampleId}…`,
    `Stock: ${state.stockForm.toUpperCase()}${largeHint}`
  );

  try {
    const res = await fetch('/api/analyze', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({
        sample_id: sampleId,
        stock_form: state.stockForm,
      }),
      signal: controller.signal,
    });
    const payload = await res.json();
    if (seq !== state.requestSeq) return;
    if (!res.ok) throw new Error(payload.error || `HTTP ${res.status}`);
    applyAnalysisResult(payload);
  } catch (err) {
    if (err.name === 'AbortError' || seq !== state.requestSeq) return;
    console.error('Analyze sample failed:', err);
    showError(err.message || 'Failed to analyze STEP sample.');
  }
}

async function analyzeUploadedBuffer(filename, arrayBuffer) {
  stopPlayback();
  if (state.activeAbort) state.activeAbort.abort();
  const controller = new AbortController();
  state.activeAbort = controller;
  const seq = ++state.requestSeq;

  state.uploadedFile = { name: filename, buffer: arrayBuffer };
  state.activeSampleId = null;

  showLoading(
    `Analyzing ${filename}…`,
    `Stock: ${state.stockForm.toUpperCase()} — extracting B-Rep symmetry & 3D delta fills`
  );

  try {
    const qs = new URLSearchParams({
      name: filename,
      stock: state.stockForm,
    });
    const res = await fetch(`/api/analyze?${qs.toString()}`, {
      method: 'POST',
      headers: { 'Content-Type': 'application/octet-stream' },
      body: arrayBuffer,
      signal: controller.signal,
    });
    const payload = await res.json();
    if (seq !== state.requestSeq) return;
    if (!res.ok) throw new Error(payload.error || `HTTP ${res.status}`);
    applyAnalysisResult(payload);
  } catch (err) {
    if (err.name === 'AbortError' || seq !== state.requestSeq) return;
    console.error('Analyze upload failed:', err);
    showError(err.message || 'Failed to analyze uploaded STEP file.');
  }
}

async function reanalyzeCurrent() {
  if (state.uploadedFile) {
    await analyzeUploadedBuffer(state.uploadedFile.name, state.uploadedFile.buffer);
  } else if (state.activeSampleId) {
    await analyzeSample(state.activeSampleId);
  }
}

// ============================================================================
// Apply Analysis Data & Render UI
// ============================================================================
function applyAnalysisResult(data) {
  hideLoading();
  state.analysis = data;
  state.step = 0;
  state.isolatedFeatureId = null;
  state.hoveredFeatureId = null;
  state.selectedFeatureId = null;

  if (viewport && viewport.ready) {
    viewport.loadAnalysis(data);
  }

  renderHeaderTelemetry();
  renderPartTelemetry();
  renderFeatureList();
  renderSliderTicks();
  syncStepState();
}

function renderHeaderTelemetry() {
  const a = state.analysis;
  if (!a) return;
  const s = a.summary || {};

  // Symmetry compression ratio pill
  const totalInst = s.total_instance_count ?? a.features.reduce((acc, f) => acc + (f.instance_count || 1), 0);
  const uniqueProto = s.unique_prototype_count ?? a.features.length;
  const ratio = s.symmetry_compression_ratio ?? (uniqueProto > 0 ? totalInst / uniqueProto : 1);
  els.symmetryRatioText.textContent = `${totalInst} inst → ${uniqueProto} proto (${fmtNum(ratio, 1)}×)`;

  // HUD top-left
  const stockForm = (a.stock?.form || 'stock').toUpperCase();
  els.stockKindBadge.textContent = stockForm;
  els.hudPartName.textContent = a.part_name || 'STEP Part';

  const dims = a.part_mesh?.dimensions_mm || a.stock?.dimensions_mm;
  const dimStr = dims ? `${fmtNum(dims.x, 1)} × ${fmtNum(dims.y, 1)} × ${fmtNum(dims.z, 1)} mm` : '';
  const modeTag = s.five_axis_mode ? ` · ${s.five_axis_mode}` : '';
  const cachedTag = a.cached ? ' · cached' : '';
  els.hudPartMeta.textContent = `${dimStr} · ${s.total_face_count ?? '—'} faces${modeTag}${cachedTag}`;
}

function renderStockClosureMeter() {
  const a = state.analysis;
  if (!a) return;
  const partPct = a.summary?.part_volume_pct ?? 0;
  const currentPct = getCurrentStockPct();
  const ordered = getOrderedFeatures();

  els.partVolPct.textContent = `${fmtNum(partPct, 1)}%`;
  els.restoredVolPct.textContent = `${fmtNum(currentPct, 1)}%`;

  // Progress bar segments: [Finished Part] + [Filled/Solid Billet] + [Active Step]
  let activeDeltaPct = 0;
  if (state.step > 0 && state.step <= ordered.length) {
    const activeFeat = ordered[state.step - 1];
    const removableShare = a.summary?.removable_stock_pct ?? (100 - partPct);
    activeDeltaPct = ((activeFeat.fill_volume_pct || 0) / 100) * removableShare;
  }

  const clamp = (v) => Math.max(0, Math.min(100, v));
  const partW = clamp(partPct);

  if (state.mode === 'defeature') {
    const totalFilledAbovePart = clamp(currentPct - partPct);
    const activeW = Math.min(activeDeltaPct, totalFilledAbovePart);
    const solidW = Math.max(0, totalFilledAbovePart - activeW);
    els.meterBarPart.style.width = `${partW.toFixed(2)}%`;
    els.meterBarFilled.style.width = `${solidW.toFixed(2)}%`;
    els.meterBarActive.style.width = `${activeW.toFixed(2)}%`;
    els.meterBarActive.style.background = 'var(--accent-amber)';
  } else {
    // Machine mode: shows remaining stock above finished part + active removal slice
    const remainingAbovePart = clamp(currentPct - partPct);
    const activeW = clamp(activeDeltaPct);
    els.meterBarPart.style.width = `${partW.toFixed(2)}%`;
    els.meterBarFilled.style.width = `${remainingAbovePart.toFixed(2)}%`;
    els.meterBarActive.style.width = `${Math.min(activeW, 100 - partW - remainingAbovePart).toFixed(2)}%`;
    els.meterBarActive.style.background = 'var(--accent-cyan)';
  }
}

function renderPartTelemetry() {
  const a = state.analysis;
  if (!a) return;
  const s = a.summary || {};
  const st = a.stock || {};

  const formLabel = st.form === 'cylinder' ? 'Cylinder Bar' : 'Rectangular Block';
  els.telStockForm.textContent = `${formLabel}${st.requested_form === 'auto' ? ' (Auto)' : ''}`;

  if (st.form === 'cylinder' && st.diameter_mm && st.height_mm) {
    els.telStockDims.textContent = `Ø${fmtNum(st.diameter_mm, 1)} × ${fmtNum(st.height_mm, 1)} mm`;
  } else if (st.dimensions_mm) {
    els.telStockDims.textContent = `${fmtNum(st.dimensions_mm.x, 1)} × ${fmtNum(st.dimensions_mm.y, 1)} × ${fmtNum(st.dimensions_mm.z, 1)} mm`;
  } else {
    els.telStockDims.textContent = '—';
  }

  const pDims = a.part_mesh?.dimensions_mm;
  els.telPartBbox.textContent = pDims
    ? `${fmtNum(pDims.x, 1)} × ${fmtNum(pDims.y, 1)} × ${fmtNum(pDims.z, 1)} mm`
    : '—';

  els.telPartVol.textContent = `${fmtNum(s.part_volume_cm3, 2)} cm³ (${fmtNum(s.part_volume_pct, 1)}%)`;
  els.telStockVol.textContent = `${fmtNum(s.stock_volume_cm3, 2)} cm³`;
  els.telDeltaVol.textContent = `${fmtNum(s.delta_volume_cm3, 2)} cm³ (${fmtNum(s.removable_stock_pct, 1)}%)`;

  const btf = s.part_volume_mm3 > 0 ? s.stock_volume_mm3 / s.part_volume_mm3 : null;
  els.telBuyToFly.textContent = btf ? `${fmtNum(btf, 2)} : 1` : '—';

  els.telFaces.textContent = `${s.total_face_count ?? '—'} faces · ${s.unique_prototype_count ?? a.features.length} groups`;
  const symParts = [];
  if (Array.isArray(s.dominant_polar_counts) && s.dominant_polar_counts.length > 0) {
    symParts.push(`${s.dominant_polar_counts.map((c) => `${c}×`).join(', ')} polar`);
  }
  if (s.mirror_plane_count > 0) {
    symParts.push(`${s.mirror_plane_count} mirror`);
  }
  els.telSymmetries.textContent = symParts.length > 0 ? symParts.join(' · ') : 'None detected';
  els.telElapsed.textContent = a.timings_ms ? `${a.timings_ms.total_ms} ms${a.cached ? ' (cached)' : ''}` : '—';
}

function renderFeatureList() {
  const a = state.analysis;
  if (!a) return;
  const ordered = getOrderedFeatures();
  const K = ordered.length;

  els.featureCountLabel.textContent = `${K} prototype ${K === 1 ? 'group' : 'groups'}`;
  els.orderHintLabel.textContent =
    state.mode === 'defeature' ? 'Finest → 100% Solid Billet' : 'Raw Billet → Finished Part';

  const frag = document.createDocumentFragment();

  // Step 0 Baseline Card
  const baseCard = document.createElement('div');
  baseCard.className = 'feature-card is-baseline';
  baseCard.dataset.step = '0';
  baseCard.innerHTML = state.mode === 'defeature'
    ? `<div><span class="fc-step-num mono">0</span> <strong style="margin-left:6px">Finished STEP Part</strong></div>
       <span class="mono" style="color:var(--text-secondary)">${fmtNum(a.summary?.part_volume_pct, 1)}%</span>`
    : `<div><span class="fc-step-num mono">0</span> <strong style="margin-left:6px">100% Raw Solid Billet</strong></div>
       <span class="mono" style="color:var(--accent-emerald)">100.0%</span>`;
  baseCard.addEventListener('click', () => {
    stopPlayback();
    state.isolatedFeatureId = null;
    setStep(0);
  });
  frag.appendChild(baseCard);

  // Ordered Feature Cards (1..K)
  ordered.forEach((f, idx) => {
    const stepNum = idx + 1;
    const card = document.createElement('div');
    card.className = 'feature-card';
    card.dataset.featureId = f.id;
    card.dataset.step = String(stepNum);
    card.setAttribute('role', 'listitem');

    const colorHex = f.color_hex || FALLBACK_PALETTE[idx % FALLBACK_PALETTE.length];
    const symBadge = formatSymmetryBadge(f);
    const procClass = getProcessTagClass(f.process_hint);
    const volPct = Math.max(0, Math.min(100, f.fill_volume_pct || 0));

    card.innerHTML = `
      <div class="fc-top">
        <div class="fc-title-group">
          <span class="fc-step-num mono">${stepNum}</span>
          <span class="fc-name">${escapeHtml(f.name)}</span>
        </div>
        <span class="fc-color-dot" style="background:${colorHex}"></span>
      </div>
      <div class="fc-tags">
        <span class="tag tag-cat">${escapeHtml(f.category_label || f.category)}</span>
        ${f.process_hint ? `<span class="tag ${procClass}">${escapeHtml(f.process_hint)}</span>` : ''}
        ${symBadge ? `<span class="tag tag-sym">◈ ${escapeHtml(symBadge)}</span>` : ''}
      </div>
      <div class="fc-vol-row mono">
        <span>+${fmtNum(f.fill_volume_cm3, 2)} cm³</span>
        <span class="fc-vol-pct">${fmtNum(volPct, 1)}% of Δ</span>
      </div>
      <div class="fc-mini-bar">
        <div class="fc-mini-bar-fill" style="width:${Math.max(2, volPct).toFixed(1)}%; background:${colorHex}"></div>
      </div>
    `;

    card.addEventListener('click', () => {
      stopPlayback();
      state.isolatedFeatureId = null;
      state.selectedFeatureId = f.id;
      setStep(stepNum);
    });

    card.addEventListener('mouseenter', () => {
      state.hoveredFeatureId = f.id;
      updateViewportHighlight();
    });
    card.addEventListener('mouseleave', () => {
      if (state.hoveredFeatureId === f.id) {
        state.hoveredFeatureId = null;
        updateViewportHighlight();
      }
    });

    frag.appendChild(card);
  });

  els.featureList.innerHTML = '';
  els.featureList.appendChild(frag);
  updateFeatureCardClasses();
}

function updateFeatureCardClasses() {
  const cards = els.featureList.querySelectorAll('.feature-card');
  cards.forEach((card) => {
    const stepNum = Number(card.dataset.step);
    const fid = card.dataset.featureId || null;
    card.classList.remove('is-current-step', 'is-completed', 'is-pending', 'is-selected');

    if (stepNum === state.step) {
      card.classList.add('is-current-step');
    } else if (stepNum > 0 && stepNum < state.step) {
      card.classList.add('is-completed');
    } else if (stepNum > state.step) {
      card.classList.add('is-pending');
    }

    if (fid && fid === state.selectedFeatureId) {
      card.classList.add('is-selected');
    }
  });
}

function renderSliderTicks() {
  const K = getOrderedFeatures().length;
  els.timelineSlider.min = '0';
  els.timelineSlider.max = String(K);
  els.timelineSlider.value = String(state.step);

  els.sliderTicks.innerHTML = '';
  if (K === 0) return;
  const frag = document.createDocumentFragment();
  for (let i = 0; i <= K; i++) {
    const tick = document.createElement('span');
    tick.className = 'slider-tick';
    tick.dataset.tick = String(i);
    frag.appendChild(tick);
  }
  els.sliderTicks.appendChild(frag);
  updateSliderTickClasses();
}

function updateSliderTickClasses() {
  const ticks = els.sliderTicks.querySelectorAll('.slider-tick');
  ticks.forEach((el) => {
    const idx = Number(el.dataset.tick);
    el.classList.remove('passed', 'current');
    if (idx === state.step) el.classList.add('current');
    else if (idx > 0 && idx < state.step) el.classList.add('passed');
  });
}

function renderInspector() {
  const f = getFeatureById(state.selectedFeatureId);
  if (!f) {
    els.inspectorEmpty.classList.remove('hidden');
    els.inspectorContent.classList.add('hidden');
    return;
  }

  els.inspectorEmpty.classList.add('hidden');
  els.inspectorContent.classList.remove('hidden');

  const modeStep = getStepForFeature(f.id);
  const modePrefix = state.mode === 'defeature' ? 'Suppress #' : 'Machining Op #';
  els.inspStepBadge.textContent = `${modePrefix}${modeStep}`;
  els.inspCategoryBadge.textContent = f.category_label || f.category;
  els.inspProcessBadge.textContent = f.process_hint || 'CNC';
  els.inspName.textContent = f.name;
  els.inspDesc.textContent = f.ordering_rationale || f.description || 'Ordered by manufacturing dependency and volumetric nesting.';

  // Symmetry card
  const n = f.instance_count || 1;
  const kind = (f.symmetry_kind || 'unique').toLowerCase();
  renderSymmetryRingSvg(els.inspSymSvg, f);

  if (f.is_symmetric && n > 1) {
    els.inspSymCount.textContent = `${n}× → 1 Prototype`;
    els.inspSymKind.textContent = kind.toUpperCase();
    const pitchStr = f.angular_pitch_deg ? `${fmtNum(f.angular_pitch_deg, 1)}° pitch` : '';
    const axisStr = Array.isArray(f.symmetry_axis)
      ? `axis [${f.symmetry_axis.map((v) => fmtNum(v, 1)).join(', ')}]`
      : '';
    els.inspSymDetail.textContent = [pitchStr, axisStr].filter(Boolean).join(' · ') || 'Repeating geometric pattern';
    els.inspSymToggleWrap.classList.remove('hidden');
  } else {
    els.inspSymCount.textContent = '1× Unique Feature';
    els.inspSymKind.textContent = 'UNIQUE';
    els.inspSymDetail.textContent = 'Non-repeating canonical geometry';
    els.inspSymToggleWrap.classList.add('hidden');
  }

  els.inspProtoFaces.textContent = String(f.prototype_face_count ?? f.total_face_count ?? '—');
  els.inspTotalFaces.textContent = String(f.total_face_count ?? '—');
  els.inspCompression.textContent = n > 1 ? `${n}:1` : '1:1';

  // Volume metrics
  els.inspVolCm3.textContent = `${fmtNum(f.fill_volume_cm3, 2)} cm³`;
  els.inspVolMm3.textContent = `${fmtNum(f.fill_volume_mm3, 0)} mm³`;
  els.inspVolPct.textContent = `${fmtNum(f.fill_volume_pct, 1)}%`;
  els.inspCumPct.textContent = `Stock reaches ${fmtNum(f.cumulative_stock_pct, 1)}%`;

  // Isolate button state
  const isIso = state.isolatedFeatureId === f.id;
  els.isolatePulseBtn.classList.toggle('active', isIso);
  els.isolatePulseLabel.textContent = isIso ? 'Exit Isolated 3D Fill' : 'Isolate & Pulse 3D Fill';

  // Sync inspector highlight scope buttons
  els.inspHighlightScope.querySelectorAll('.seg-btn').forEach((btn) => {
    btn.classList.toggle('active', btn.dataset.scope === state.highlightScope);
  });
}

function updateViewportHighlight() {
  if (!viewport || !viewport.ready) return;
  const targetId = state.hoveredFeatureId || state.isolatedFeatureId || state.selectedFeatureId;
  const feat = getFeatureById(targetId);
  viewport.setHighlightedFeature(feat, state.highlightScope);
}

function syncStepState() {
  const a = state.analysis;
  const ordered = getOrderedFeatures();
  const K = ordered.length;

  els.timelineSlider.value = String(state.step);
  els.prevStepBtn.disabled = state.step <= 0;
  els.nextStepBtn.disabled = state.step >= K;

  // Timeline dock labels & top-left step banner
  els.tlStepCounter.textContent = `Step ${state.step} / ${K}`;
  const currentPct = getCurrentStockPct();
  els.tlStepPct.textContent = state.mode === 'defeature'
    ? `${fmtNum(currentPct, 1)}% solid stock`
    : `${fmtNum(currentPct, 1)}% stock remaining`;

  if (state.isolatedFeatureId) {
    const isoFeat = getFeatureById(state.isolatedFeatureId);
    els.tlStepName.textContent = isoFeat ? `Isolated: ${isoFeat.name}` : 'Isolated Feature';
    els.hudStepBanner.classList.remove('hidden');
    els.hudStepLabel.textContent = `Isolating 3D Fill — ${isoFeat?.name || ''}`;
  } else if (state.step === 0) {
    const title = state.mode === 'defeature'
      ? 'Finished STEP CAD Part (0 features suppressed)'
      : '100.0% Solid Raw Stock Billet (Ready to machine)';
    els.tlStepName.textContent = title;
    els.hudStepBanner.classList.remove('hidden');
    els.hudStepLabel.textContent = `Step 0 — ${state.mode === 'defeature' ? 'Finished CAD Part' : '100% Solid Billet'}`;
  } else {
    const activeFeat = ordered[state.step - 1];
    const verb = state.mode === 'defeature' ? 'Suppressing' : 'Machining';
    const sym = activeFeat ? formatSymmetryBadge(activeFeat) : null;
    const symSuffix = sym ? ` (${sym})` : '';
    els.tlStepName.textContent = activeFeat ? `${verb}: ${activeFeat.name}${symSuffix}` : '';
    els.hudStepBanner.classList.remove('hidden');
    els.hudStepLabel.textContent = activeFeat
      ? `Step ${state.step}/${K} — ${verb} ${activeFeat.name}`
      : '';
  }

  // Update legend labels by mode
  els.legendActiveLabel.textContent = state.mode === 'defeature' ? 'Newly Filled Step' : 'Active Cut Volume';
  els.legendFilledLabel.textContent = state.mode === 'defeature' ? 'Restored Billet' : 'Uncut Stock';

  // Sync body class for mode theming
  document.body.classList.toggle('mode-machine', state.mode === 'machine');

  renderStockClosureMeter();
  updateFeatureCardClasses();
  updateSliderTickClasses();
  renderInspector();

  if (viewport && viewport.ready && a) {
    viewport.updateTimelineVisuals(a.features, state.mode, state.step, state.isolatedFeatureId);
    updateViewportHighlight();
  }
}

function setStep(newStep) {
  const K = getOrderedFeatures().length;
  state.step = Math.max(0, Math.min(K, newStep));
  if (state.step > 0) {
    const ordered = getOrderedFeatures();
    const activeFeat = ordered[state.step - 1];
    if (activeFeat) {
      state.selectedFeatureId = activeFeat.id;
    }
  }
  syncStepState();

  // Scroll active card gently into view
  const activeCard = els.featureList.querySelector(`.feature-card[data-step="${state.step}"]`);
  if (activeCard) {
    activeCard.scrollIntoView({ block: 'nearest', behavior: 'smooth' });
  }
}

function setMode(newMode) {
  if (state.mode === newMode) return;
  stopPlayback();
  state.mode = newMode;
  state.isolatedFeatureId = null;

  // Map current step cleanly to equivalent visual state in inverse mode
  const K = state.analysis?.features?.length || 0;
  state.step = Math.max(0, Math.min(K, K - state.step));

  els.modeToggle.querySelectorAll('.mode-btn').forEach((btn) => {
    const active = btn.dataset.mode === newMode;
    btn.classList.toggle('active', active);
    btn.setAttribute('aria-selected', String(active));
  });

  renderFeatureList();
  renderSliderTicks();
  syncStepState();
}

function setHighlightScope(scope) {
  state.highlightScope = scope;
  if (viewport) viewport.opts.highlightScope = scope;

  els.highlightScopeLabel.textContent = scope === 'prototype' ? '1× Prototype' : 'All N× Instances';
  els.toggleHighlightScope.classList.toggle('active', scope === 'all');
  renderInspector();
  updateViewportHighlight();
}

// ============================================================================
// Playback Controls
// ============================================================================
function startPlayback() {
  const K = getOrderedFeatures().length;
  if (K === 0) return;
  state.isolatedFeatureId = null;
  if (state.step >= K) {
    setStep(0);
  }
  state.playing = true;
  els.playIcon.classList.add('hidden');
  els.pauseIcon.classList.remove('hidden');

  const tick = () => {
    if (!state.playing) return;
    if (state.step < K) {
      setStep(state.step + 1);
      state.playTimer = setTimeout(tick, state.playIntervalMs);
    } else {
      stopPlayback();
    }
  };
  state.playTimer = setTimeout(tick, state.playIntervalMs);
}

function stopPlayback() {
  state.playing = false;
  if (state.playTimer) {
    clearTimeout(state.playTimer);
    state.playTimer = null;
  }
  els.playIcon.classList.remove('hidden');
  els.pauseIcon.classList.add('hidden');
}

function togglePlayback() {
  if (state.playing) stopPlayback();
  else startPlayback();
}

function escapeHtml(str) {
  return String(str || '')
    .replace(/&/g, '&amp;')
    .replace(/</g, '&lt;')
    .replace(/>/g, '&gt;')
    .replace(/"/g, '&quot;');
}

// ============================================================================
// Event Wiring
// ============================================================================
function wireEvents() {
  // Sample selector
  els.sampleSelect.addEventListener('change', (e) => {
    if (e.target.value) analyzeSample(e.target.value);
  });

  // File picker
  els.openStepBtn.addEventListener('click', () => els.stepFileInput.click());
  els.stepFileInput.addEventListener('change', async (e) => {
    const file = e.target.files?.[0];
    if (!file) return;
    const buf = await file.arrayBuffer();
    e.target.value = '';
    await analyzeUploadedBuffer(file.name, buf);
  });

  // Drag-and-drop STEP anywhere on window
  let dragDepth = 0;
  window.addEventListener('dragenter', (e) => {
    e.preventDefault();
    dragDepth++;
    els.dropOverlay.classList.remove('hidden');
  });
  window.addEventListener('dragover', (e) => {
    e.preventDefault();
  });
  window.addEventListener('dragleave', (e) => {
    e.preventDefault();
    dragDepth = Math.max(0, dragDepth - 1);
    if (dragDepth === 0) els.dropOverlay.classList.add('hidden');
  });
  window.addEventListener('drop', async (e) => {
    e.preventDefault();
    dragDepth = 0;
    els.dropOverlay.classList.add('hidden');
    const file = e.dataTransfer?.files?.[0];
    if (!file) return;
    if (!/\.(step|stp)$/i.test(file.name)) {
      showError(`Unsupported file "${file.name}". Please drop a .step or .stp CAD file.`);
      return;
    }
    const buf = await file.arrayBuffer();
    await analyzeUploadedBuffer(file.name, buf);
  });

  // Stock form segmented toggle
  els.stockFormToggle.addEventListener('click', (e) => {
    const btn = e.target.closest('.seg-btn');
    if (!btn) return;
    const nextForm = btn.dataset.stock;
    if (nextForm === state.stockForm) return;
    state.stockForm = nextForm;
    els.stockFormToggle.querySelectorAll('.seg-btn').forEach((b) => {
      b.classList.toggle('active', b.dataset.stock === nextForm);
    });
    reanalyzeCurrent();
  });

  // Mode toggle
  els.modeToggle.addEventListener('click', (e) => {
    const btn = e.target.closest('.mode-btn');
    if (!btn) return;
    setMode(btn.dataset.mode);
  });

  // Reset step button
  els.stepResetStateBtn.addEventListener('click', () => {
    stopPlayback();
    state.isolatedFeatureId = null;
    setStep(0);
  });

  // Retry button
  els.retryBtn.addEventListener('click', () => {
    els.errorOverlay.classList.add('hidden');
    if (state.uploadedFile || state.activeSampleId) reanalyzeCurrent();
    else fetchSamples();
  });

  // Dismiss offline banner
  if (els.dismissOfflineBtn) {
    els.dismissOfflineBtn.addEventListener('click', () => {
      document.getElementById('offlineBanner')?.classList.add('hidden');
    });
  }

  // Timeline controls
  els.prevStepBtn.addEventListener('click', () => {
    stopPlayback();
    state.isolatedFeatureId = null;
    setStep(state.step - 1);
  });
  els.nextStepBtn.addEventListener('click', () => {
    stopPlayback();
    state.isolatedFeatureId = null;
    setStep(state.step + 1);
  });
  els.playPauseBtn.addEventListener('click', togglePlayback);
  els.timelineSlider.addEventListener('input', (e) => {
    stopPlayback();
    state.isolatedFeatureId = null;
    setStep(Number(e.target.value));
  });
  els.playSpeedSelect.addEventListener('change', (e) => {
    state.playIntervalMs = Number(e.target.value) || 1200;
  });

  // Viewport display toggles
  els.toggleStockGhost.addEventListener('click', () => {
    if (!viewport) return;
    viewport.opts.showStockGhost = !viewport.opts.showStockGhost;
    els.toggleStockGhost.classList.toggle('active', viewport.opts.showStockGhost);
    viewport.applyDisplayOptions();
  });
  els.toggleCadEdges.addEventListener('click', () => {
    if (!viewport) return;
    viewport.opts.showCadEdges = !viewport.opts.showCadEdges;
    els.toggleCadEdges.classList.toggle('active', viewport.opts.showCadEdges);
    viewport.applyDisplayOptions();
  });
  els.toggleColorByFeature.addEventListener('click', () => {
    if (!viewport) return;
    viewport.opts.colorByFeature = !viewport.opts.colorByFeature;
    els.toggleColorByFeature.classList.toggle('active', viewport.opts.colorByFeature);
    viewport.applyDisplayOptions();
  });
  els.toggleXray.addEventListener('click', () => {
    if (!viewport) return;
    viewport.opts.xrayPart = !viewport.opts.xrayPart;
    els.toggleXray.classList.toggle('active', viewport.opts.xrayPart);
    viewport.applyDisplayOptions();
  });
  els.toggleHighlightScope.addEventListener('click', () => {
    setHighlightScope(state.highlightScope === 'all' ? 'prototype' : 'all');
  });

  // Camera buttons
  document.querySelectorAll('.cam-btn').forEach((btn) => {
    btn.addEventListener('click', () => {
      if (viewport) viewport.setCameraPreset(btn.dataset.cam, true);
    });
  });

  // Inspector controls
  els.inspHighlightScope.addEventListener('click', (e) => {
    const btn = e.target.closest('.seg-btn');
    if (!btn) return;
    setHighlightScope(btn.dataset.scope);
  });

  els.isolatePulseBtn.addEventListener('click', () => {
    if (!state.selectedFeatureId) return;
    stopPlayback();
    state.isolatedFeatureId =
      state.isolatedFeatureId === state.selectedFeatureId ? null : state.selectedFeatureId;
    syncStepState();
  });

  els.jumpToFeatureBtn.addEventListener('click', () => {
    if (!state.selectedFeatureId) return;
    stopPlayback();
    state.isolatedFeatureId = null;
    setStep(getStepForFeature(state.selectedFeatureId));
  });

  els.focusFeatureBtn.addEventListener('click', () => {
    const feat = getFeatureById(state.selectedFeatureId);
    if (viewport && feat) viewport.focusFeature(feat);
  });

  // Keyboard shortcuts
  window.addEventListener('keydown', (e) => {
    if (e.target && ['INPUT', 'SELECT', 'TEXTAREA'].includes(e.target.tagName)) return;
    if (e.metaKey || e.ctrlKey || e.altKey) return;

    switch (e.key) {
      case ' ':
        e.preventDefault();
        togglePlayback();
        break;
      case 'ArrowRight':
        e.preventDefault();
        stopPlayback();
        state.isolatedFeatureId = null;
        setStep(state.step + 1);
        break;
      case 'ArrowLeft':
        e.preventDefault();
        stopPlayback();
        state.isolatedFeatureId = null;
        setStep(state.step - 1);
        break;
      case 'm':
      case 'M':
        setMode(state.mode === 'defeature' ? 'machine' : 'defeature');
        break;
      case 'g':
      case 'G':
        els.toggleStockGhost.click();
        break;
      case 'e':
      case 'E':
        els.toggleCadEdges.click();
        break;
      case 'c':
      case 'C':
        els.toggleColorByFeature.click();
        break;
      case 'x':
      case 'X':
        els.toggleXray.click();
        break;
      case 'p':
      case 'P':
        setHighlightScope(state.highlightScope === 'all' ? 'prototype' : 'all');
        break;
      case 'r':
      case 'R':
        if (viewport) viewport.setCameraPreset('reset', true);
        break;
      case 'Escape':
        if (state.isolatedFeatureId) {
          state.isolatedFeatureId = null;
          syncStepState();
        }
        break;
    }
  });
}

// ============================================================================
// Bootstrap
// ============================================================================
async function bootstrap() {
  wireEvents();

  const threeOk = await loadThreeModules();
  if (threeOk) {
    viewport = new CadViewport(els.viewportCanvasHost, {
      onPickFeature: (featId) => {
        state.selectedFeatureId = featId;
        updateFeatureCardClasses();
        renderInspector();
        updateViewportHighlight();
        const card = els.featureList.querySelector(`.feature-card[data-feature-id="${featId}"]`);
        if (card) card.scrollIntoView({ block: 'nearest', behavior: 'smooth' });
      },
    });
    viewport.init();
  }

  await fetchSamples();
}

bootstrap();
