/**
 * Smooth camera tracking, independent of Offline Demo and XR state.
 * MuJoCo uses Z-up; the existing renderer rotates worldGroup by -90 degrees
 * about X, so MJCF (x,y,z) appears in Three.js at (x,z,-y).
 *
 * OrbitControls requires translating camera.position and controls.target by
 * the same delta. Translating just the target changes camera orientation and
 * makes user orbit/zoom feel broken.
 */
export function followCameraRoot(camera, controls, rootXYZ, settings, dtSeconds) {
  if (!settings?.enabled || !camera || !controls || !rootXYZ) return false;
  if (![rootXYZ[0], rootXYZ[1], rootXYZ[2]].every(Number.isFinite)) return false;
  const offset = Number.isFinite(settings.heightOffset) ? settings.heightOffset : .05;
  const smoothTime = Math.max(.001, Number(settings.smoothTime) || .20);
  const dt = Math.min(.1, Math.max(0, Number(dtSeconds) || 0));
  const alpha = 1 - Math.exp(-dt / smoothTime);
  const desiredX = rootXYZ[0];
  const desiredY = rootXYZ[2] + offset;
  const desiredZ = -rootXYZ[1];
  const dx = (desiredX - controls.target.x) * alpha;
  const dy = (desiredY - controls.target.y) * alpha;
  const dz = (desiredZ - controls.target.z) * alpha;
  camera.position.x += dx;
  camera.position.y += dy;
  camera.position.z += dz;
  controls.target.x += dx;
  controls.target.y += dy;
  controls.target.z += dz;
  return true;
}
