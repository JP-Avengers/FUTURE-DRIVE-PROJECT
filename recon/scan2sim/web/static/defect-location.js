export function hasSceneCenter(defect) {
  const p = defect?.center_scene;
  return Array.isArray(p) && p.length === 3 && p.every(Number.isFinite);
}
