// Positive world-Z MuJoCo contact support, in the 31 G1 body order.
// This is OUTPUT-ONLY: never changes qpos, controller forces or the simulation.
// mj_rnePostConstraint populates cfrc_ext (torque XYZ, force XYZ).
// Subtract direct external xfrc_applied (force XYZ, torque XYZ), so VRH1/VFC1
// and Direct Grab cannot masquerade as a supporting contact.
export function readContactSupport(mujoco, model, data, bodyIds) {
  if (typeof mujoco?.mj_rnePostConstraint !== 'function') {
    throw Error('MuJoCo WASM binding lacks mj_rnePostConstraint');
  }
  mujoco.mj_rnePostConstraint(model, data);
  const ext = data.cfrc_ext, applied = data.xfrc_applied;
  if (!ext || ext.length < 6 * model.nbody ||
      !applied || applied.length < 6 * model.nbody) {
    throw Error('MuJoCo cfrc_ext or xfrc_applied is not available');
  }
  if (bodyIds.length !== 31) throw Error(`Expected 31 G1 bodies, got ${bodyIds.length}`);
  const supportZ = new Float32Array(31);
  for (let i=0; i<31; i++) {
    const b = bodyIds[i];
    if (!Number.isInteger(b) || b <= 0 || b >= model.nbody) {
      throw Error(`Invalid G1 MuJoCo body index ${b}`);
    }
    const contactWorldZ = ext[6*b + 5] - applied[6*b + 2];
    if (!Number.isFinite(contactWorldZ)) throw Error(`Invalid support Z for body ${b}`);
    supportZ[i] = Math.max(0, contactWorldZ);
  }
  return supportZ;
}
