import * as THREE from "three";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";
import { GLTFLoader } from "three/addons/loaders/GLTFLoader.js";

export function createViewer(onSelect) {
  const $ = id => document.getElementById(id);
  const view = $("view");
  const renderer = new THREE.WebGLRenderer({ antialias: true });
  renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
  renderer.localClippingEnabled = true;
  view.append(renderer.domElement);
  const scene = new THREE.Scene();
  const camera = new THREE.PerspectiveCamera(50, 1, 0.05, 2000);
  camera.position.set(6, 8, 6);
  const controls = new OrbitControls(camera, renderer.domElement);
  controls.enableDamping = true;
  scene.add(new THREE.HemisphereLight(0xffffff, 0x59606e, 1.6));
  const sun = new THREE.DirectionalLight(0xffffff, 1.6); sun.position.set(3, 5, 2); scene.add(sun);
  const clipPlane = new THREE.Plane(new THREE.Vector3(0, -1, 0), 1000);
  const markers = new THREE.Group(); scene.add(markers);
  let patchVisible = false;
  let model = null, bounds = null, generation = 0;
  const toView = (p) => new THREE.Vector3(p[0], p[2], -p[1]);
  // 결함에 장면 좌표가 없으면 표식 · 카메라 이동을 건너뜀 (목록 쪽 index.html 과 같은 기준)
  const hasSceneCenter = (d) => Array.isArray(d?.center_scene) && d.center_scene.length === 3 && d.center_scene.every(Number.isFinite);

  function resize() { const w = view.clientWidth, h = view.clientHeight; renderer.setSize(w, h); camera.aspect = w / Math.max(h, 1); camera.updateProjectionMatrix(); }
  new ResizeObserver(resize).observe(view); resize();
  function bg() { renderer.setClearColor(getComputedStyle(document.documentElement).getPropertyValue("--view").trim() || "#e9ecf1"); }
  bg(); matchMedia("(prefers-color-scheme: dark)").addEventListener("change", bg);
  (function loop() { requestAnimationFrame(loop); controls.update(); const t = performance.now() / 400; for (const m of markers.children) if (m.userData.sel && !m.userData.ring) m.children[0].material.opacity = 0.35 + 0.25 * Math.sin(t); renderer.render(scene, camera); })();

  function release(group) {
    if (!group) return;
    const resources = new Set();
    group.traverse(object => {
      if (object.geometry) resources.add(object.geometry);
      for (const material of [].concat(object.material || [])) {
        resources.add(material);
        for (const value of Object.values(material)) if (value?.isTexture) resources.add(value);
      }
    });
    for (const resource of resources) resource.dispose();
  }
  function clear() {
    ++generation;
    if (model) { scene.remove(model); release(model); }
    release(markers);
    markers.clear();
    model = bounds = null;
    patchVisible = false;
  }
  async function load(url, ceiling) {
    clear();
    const token = generation;
    const g = await new GLTFLoader().loadAsync(url);
    if (token !== generation) { release(g.scene); return false; }
    model = g.scene;
    const originals = new Set();
    model.traverse(o => {
      if (!o.isMesh) return;
      const patch = o.userData.name === "FloorPatch" || o.name === "FloorPatch";
      patchVisible ||= patch;
      function unlit(old) {
        originals.add(old);
        const settings = { side: THREE.DoubleSide, clippingPlanes: [clipPlane] };
        if (patch) return new THREE.MeshBasicMaterial({ ...settings, color: 0x14b8a6 });
        if (old.map) return new THREE.MeshBasicMaterial({ ...settings, map: old.map });
        if (o.geometry.hasAttribute("color")) return new THREE.MeshBasicMaterial({ ...settings, vertexColors: true });
        o.geometry.computeVertexNormals();
        return new THREE.MeshLambertMaterial({ ...settings, color: 0xc4cad6 });
      }
      o.material = Array.isArray(o.material) ? o.material.map(unlit) : unlit(o.material);
    });
    for (const original of originals) original.dispose();
    scene.add(model);
    bounds = new THREE.Box3().setFromObject(model);
    $("clip").value = ceiling ? 55 : 100;
    setClip();
    fit(true);
    return true;
  }
  function setClip() {
    if (!bounds) return;
    const h = THREE.MathUtils.lerp(bounds.min.y, bounds.max.y, Number($("clip").value) / 100);
    clipPlane.constant = $("clip").value >= 100 ? bounds.max.y + 1 : h;
    $("clipV").textContent = $("clip").value >= 100 ? "안 자름" : `${h.toFixed(1)} m 위`;
  }
  $("clip").oninput = setClip;
  function fit(top) {
    if (!bounds) return;
    const c = bounds.getCenter(new THREE.Vector3()), s = bounds.getSize(new THREE.Vector3());
    const halfAngle = Math.atan(Math.tan(THREE.MathUtils.degToRad(camera.fov / 2)) * Math.min(1, camera.aspect));
    const distance = Math.max(0.5, s.length() / 2) * 1.08 / Math.sin(halfAngle);
    const direction = top ? new THREE.Vector3(0, 1, 0.0001) : new THREE.Vector3(1, 1.3, 1);
    controls.target.copy(c);
    camera.position.copy(c).addScaledVector(direction.normalize(), distance);
    camera.far = Math.max(2000, distance * 8);
    camera.updateProjectionMatrix();
    controls.update();
  }
  $("fit").onclick = () => fit(false);
  $("topv").onclick = () => fit(true);

  // 넓은 결함의 실제 자리: footprint_scene = { tile_m, tiles: [[x, y, z] …] } (장면 좌표, 타일 중심). 없거나 모양이 다르면 빈 배열 → 전처럼 원
  function footprint(d) {
    const f = d?.footprint_scene;
    if (!f || !(Number(f.tile_m) > 0) || !Array.isArray(f.tiles)) return [];
    return f.tiles.filter(q => Array.isArray(q) && q.length === 3 && q.every(Number.isFinite));
  }
  function drawMarkers(defects, selected) {
    release(markers);
    markers.clear();
    if (!model) return;
    for (const d of defects) {
      if (!hasSceneCenter(d)) continue;
      const col = d.severity === "fail" ? 0xe5323e : 0xe39a1c, sel = selected === d.id, r = Math.max(0.25, Number(d.radius_m) || 0);
      const g = new THREE.Group(); g.userData = { id: d.id, sel };
      const ring = new THREE.Mesh(new THREE.TorusGeometry(r, sel ? 0.05 : 0.025, 8, 48), new THREE.MeshBasicMaterial({ color: col, depthTest: false, depthWrite: false }));
      ring.rotation.x = Math.PI / 2; ring.position.y = 0.04;
      const tiles = footprint(d);
      if (tiles.length) {
        // 넓게 이어진 결함 (엔진이 반경 3 m 이상에 footprint_scene 을 냄): 중심 · 반경의 원은 건물 밖까지 덮어 자리를 알 수 없음 → 표본이 있는 타일만 칠함.
        // 핀과 작은 고리는 중심에서 가장 가까운 타일에 (중심이 결함 자리 밖일 수 있음 — ㄱ자 복도)
        const t = Number(d.footprint_scene.tile_m), h = sel ? 0.5 : 0.06, c = toView(d.center_scene), m4 = new THREE.Matrix4();
        const area = new THREE.InstancedMesh(new THREE.BoxGeometry(t, h, t), new THREE.MeshBasicMaterial({ color: col, transparent: true, opacity: sel ? 0.5 : 0.3, depthTest: false, depthWrite: false }), tiles.length);
        let near = null, best = Infinity;
        tiles.forEach((q, i) => {
          const v = toView(q).sub(c), far = v.x * v.x + v.z * v.z;
          if (far < best) { best = far; near = v.clone(); }
          area.setMatrixAt(i, m4.makeTranslation(v.x, v.y + h / 2, v.z));
        });
        area.instanceMatrix.needsUpdate = true;
        area.frustumCulled = false;                             // 타일이 수십 m 에 걸쳐 있어 원점 기준으로 잘리면 안 됨
        area.computeBoundingSphere();
        const mark = new THREE.Mesh(new THREE.TorusGeometry(0.4, sel ? 0.05 : 0.025, 8, 32), ring.material);
        mark.rotation.x = Math.PI / 2; mark.position.set(near.x, near.y + 0.04, near.z);
        const pin = new THREE.Mesh(new THREE.CylinderGeometry(0.02, 0.02, sel ? 2.2 : 1.0, 8), ring.material);
        pin.position.set(near.x, near.y + (sel ? 2.2 : 1.0) / 2, near.z);
        ring.geometry.dispose();
        g.add(area, mark, pin);                                 // 첫 자식 = 깜박이는 면 (아래 loop)
      } else if (d.type === "path_blocked") {
        g.userData.ring = r;                                    // 고리만 그림 — 누를 자리는 아래 pointerup 에서 반경으로 잡음
        g.add(ring);
      } else {
        const disc = new THREE.Mesh(new THREE.CylinderGeometry(r, r, sel ? 0.5 : 0.06, 40), new THREE.MeshBasicMaterial({ color: col, transparent: true, opacity: sel ? 0.5 : 0.15, depthTest: false, depthWrite: false }));
        disc.position.y = sel ? 0.25 : 0.03;
        const pin = new THREE.Mesh(new THREE.CylinderGeometry(0.02, 0.02, sel ? 2.2 : 1.0, 8), new THREE.MeshBasicMaterial({ color: col, depthTest: false, depthWrite: false }));
        pin.position.y = (sel ? 2.2 : 1.0) / 2;
        g.add(disc, ring, pin);
      }
      g.renderOrder = 10;
      g.position.copy(toView(d.center_scene));
      markers.add(g);
    }
  }
  function focusDefect(d) {
    if (!hasSceneCenter(d)) return;
    const p = toView(d.center_scene), r = Math.max(Number(d.radius_m) || 0, 1.5);
    controls.target.copy(p);
    camera.position.set(p.x + r * 1.6, p.y + r * 2.6, p.z + r * 1.6);
  }


  const raycaster = new THREE.Raycaster();
  let press;
  const canvas = renderer.domElement;
  canvas.addEventListener("pointerdown", event => {
    press = event.isPrimary && event.button === 0 ? [event.clientX, event.clientY] : null;
  });
  canvas.addEventListener("pointercancel", () => { press = null; });
  canvas.addEventListener("pointerup", event => {
    const start = press;
    press = null;
    if (!start || !event.isPrimary || Math.hypot(event.clientX - start[0], event.clientY - start[1]) > 5) return;
    const rect = canvas.getBoundingClientRect();
    const mouse = new THREE.Vector2((event.clientX - rect.left) / rect.width * 2 - 1,
      1 - (event.clientY - rect.top) / rect.height * 2);
    raycaster.setFromCamera(mouse, camera);
    const hits = raycaster.intersectObjects(markers.children, true);
    const groups = [...new Set(hits.map(hit => hit.object.parent))];
    // 고리만 있는 표식은 선이 가늘어 폰에서 누르기 어려움 — 고리 안쪽과 선 바깥 약 12px 까지 누른 것으로 봄 (작은 고리 먼저)
    const ground = new THREE.Vector3(), floor = new THREE.Plane(new THREE.Vector3(0, 1, 0), 0);
    const pixel = 2 * Math.tan(THREE.MathUtils.degToRad(camera.fov / 2)) / rect.height;
    groups.push(...markers.children.filter(group => {
      if (!group.userData.ring || groups.includes(group)) return false;
      floor.constant = -group.position.y;
      if (!raycaster.ray.intersectPlane(floor, ground)) return false;
      const slack = 12 * pixel * ground.distanceTo(camera.position);
      return Math.hypot(ground.x - group.position.x, ground.z - group.position.z) <= group.userData.ring + slack;
    }).sort((a, b) => a.userData.ring - b.userData.ring));
    if (!groups.length) return;
    const active = groups.find(group => group.userData.sel);
    if (!active) {
      onSelect(groups[0].userData.id);
      return;
    }
    // 선택 표식은 더 높다. 교차 거리 대신 목록 순서로 겹친 표식을 순회한다.
    const ordered = markers.children.filter(group => groups.includes(group));
    onSelect(ordered[(ordered.indexOf(active) + 1) % ordered.length].userData.id);
  });

  return { clear, load, drawMarkers, focusDefect, hasPatch: () => patchVisible };
}
