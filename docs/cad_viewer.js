import * as THREE from 'https://esm.sh/three@0.170.0';
import { OrbitControls } from 'https://esm.sh/three@0.170.0/examples/jsm/controls/OrbitControls.js';
import { STLLoader } from 'https://esm.sh/three@0.170.0/examples/jsm/loaders/STLLoader.js';

export function initCadViewer(containerId, config) {
  const host = document.getElementById(containerId);
  if (!host) return;
  const stage = host.querySelector('.cad-stage');
  const statusEl = host.querySelector('.cad-status');
  const legendEl = host.querySelector('.cad-legend');
  const explodeEl = host.querySelector('.cad-explode');
  const explodeVal = host.querySelector('.cad-explode-val');

  let renderer;
  try {
    renderer = new THREE.WebGLRenderer({ antialias: true, alpha: false });
  } catch (e) {
    if (statusEl) statusEl.textContent = 'WebGL unavailable in this browser.';
    return;
  }
  renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
  renderer.setSize(stage.clientWidth, stage.clientHeight);
  renderer.outputColorSpace = THREE.SRGBColorSpace;
  renderer.toneMapping = THREE.ACESFilmicToneMapping;
  renderer.toneMappingExposure = 1.15;
  stage.appendChild(renderer.domElement);

  const scene = new THREE.Scene();
  scene.background = new THREE.Color(config.bg || 0x0b121c);

  const camera = new THREE.PerspectiveCamera(36, stage.clientWidth / stage.clientHeight, 0.5, 4000);
  const controls = new OrbitControls(camera, renderer.domElement);
  controls.enableDamping = true;
  controls.dampingFactor = 0.07;
  controls.autoRotate = true;
  controls.autoRotateSpeed = 1.1;

  scene.add(new THREE.HemisphereLight(0xe2f1ff, 0x1e293b, 1.15));
  const key = new THREE.DirectionalLight(0xffffff, 1.55);
  key.position.set(160, 220, 180);
  scene.add(key);
  const rim = new THREE.DirectionalLight(0x7dd3fc, 0.75);
  rim.position.set(-180, 110, -160);
  scene.add(rim);
  const fill = new THREE.DirectionalLight(0xfde68a, 0.45);
  fill.position.set(0, -140, 120);
  scene.add(fill);

  // Rotate CAD Z-up coordinate system into Three.js Y-up
  const root = new THREE.Group();
  root.rotation.x = -Math.PI / 2;
  scene.add(root);

  const parts = [];
  const materials = [];
  const loader = new STLLoader();

  for (const prim of (config.primitives || [])) {
    let geo;
    if (prim.type === 'box') {
      geo = new THREE.BoxGeometry(prim.size[0], prim.size[1], prim.size[2]);
    } else if (prim.type === 'cylinder') {
      geo = new THREE.CylinderGeometry(prim.r, prim.r, prim.len, 28);
      if (prim.axis === 'x') geo.rotateZ(Math.PI / 2);
      else if (prim.axis === 'z') geo.rotateX(Math.PI / 2);
    }
    if (!geo) continue;
    const mat = new THREE.MeshStandardMaterial({
      color: prim.color,
      metalness: prim.metalness ?? 0.35,
      roughness: prim.roughness ?? 0.45,
    });
    materials.push(mat);
    const mesh = new THREE.Mesh(geo, mat);
    const basePos = new THREE.Vector3(...(prim.pos || [0, 0, 0]));
    mesh.position.copy(basePos);
    root.add(mesh);
    parts.push({
      mesh,
      basePos,
      explode: new THREE.Vector3(...(prim.explode || [0, 0, 0])),
      name: prim.name,
      color: prim.color,
    });
  }

  let loaded = 0;
  let totalTris = 0;
  const totalFiles = config.parts.length;

  function fitCamera(view) {
    const box = new THREE.Box3().setFromObject(root);
    if (box.isEmpty()) return;
    const center = box.getCenter(new THREE.Vector3());
    const size = box.getSize(new THREE.Vector3());
    const maxDim = Math.max(size.x, size.y, size.z, 20);
    const dist = maxDim * 1.6;
    controls.target.copy(center);
    if (view === 'top') {
      camera.position.set(center.x, center.y + dist * 1.15, center.z + 0.01);
    } else if (view === 'front') {
      camera.position.set(center.x, center.y + dist * 0.18, center.z + dist * 1.1);
    } else {
      camera.position.set(center.x + dist * 0.78, center.y + dist * 0.62, center.z + dist * 0.85);
    }
    controls.update();
  }

  function applyExplode(t) {
    for (const p of parts) {
      p.mesh.position.set(
        p.basePos.x + p.explode.x * t,
        p.basePos.y + p.explode.y * t,
        p.basePos.z + p.explode.z * t
      );
    }
    if (explodeVal) explodeVal.textContent = Math.round(t * 100) + '%';
  }

  if (legendEl) {
    const items = [...config.parts, ...(config.primitives || [])];
    legendEl.innerHTML = items.map(it =>
      `<span class="cad-chip"><i style="background:#${it.color.toString(16).padStart(6, '0')}"></i>${it.name}</span>`
    ).join('');
  }

  config.parts.forEach((part) => {
    loader.load(
      part.url,
      (geometry) => {
        geometry.computeVertexNormals();
        totalTris += geometry.attributes.position.count / 3;
        const mat = new THREE.MeshStandardMaterial({
          color: part.color,
          metalness: part.metalness ?? 0.18,
          roughness: part.roughness ?? 0.42,
        });
        materials.push(mat);
        const mesh = new THREE.Mesh(geometry, mat);
        const basePos = new THREE.Vector3(0, 0, 0);
        root.add(mesh);
        parts.push({
          mesh,
          basePos,
          explode: new THREE.Vector3(...(part.explode || [0, 0, 0])),
          name: part.name,
          color: part.color,
        });
        loaded++;
        if (loaded === totalFiles) {
          const box = new THREE.Box3().setFromObject(root);
          const c = box.getCenter(new THREE.Vector3());
          root.position.set(-c.x, -box.min.y, -c.z);
          const span = Math.max(box.getSize(new THREE.Vector3()).x, box.getSize(new THREE.Vector3()).z, 80);
          const grid = new THREE.GridHelper(
            Math.ceil((span * 1.6) / 10) * 10,
            16,
            config.gridColor1 ?? 0x334155,
            config.gridColor2 ?? 0x1e293b
          );
          grid.position.y = -0.2;
          scene.add(grid);
          fitCamera('iso');
          if (statusEl) {
            statusEl.textContent = `${totalFiles} STL parts · ${Math.round(totalTris).toLocaleString()} triangles · Drag to orbit, scroll to zoom`;
          }
        }
      },
      undefined,
      () => {
        if (statusEl) statusEl.textContent = `Failed to load ${part.url}`;
      }
    );
  });

  if (explodeEl) {
    explodeEl.addEventListener('input', (e) => applyExplode(Number(e.target.value) / 100));
  }
  host.querySelectorAll('[data-cad-act]').forEach((btn) => {
    btn.addEventListener('click', () => {
      const act = btn.getAttribute('data-cad-act');
      if (act === 'iso' || act === 'top' || act === 'front') {
        controls.autoRotate = false;
        fitCamera(act);
      } else if (act === 'wire') {
        const next = !materials[0]?.wireframe;
        materials.forEach((m) => (m.wireframe = next));
        btn.classList.toggle('active', next);
      } else if (act === 'spin') {
        controls.autoRotate = !controls.autoRotate;
        btn.classList.toggle('active', controls.autoRotate);
      }
    });
  });

  const ro = new ResizeObserver(() => {
    const w = stage.clientWidth;
    const h = stage.clientHeight;
    if (w > 0 && h > 0) {
      camera.aspect = w / h;
      camera.updateProjectionMatrix();
      renderer.setSize(w, h);
    }
  });
  ro.observe(stage);

  function animate() {
    requestAnimationFrame(animate);
    controls.update();
    renderer.render(scene, camera);
  }
  animate();
}
