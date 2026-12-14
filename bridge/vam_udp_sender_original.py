# Original code authored by Xue Bin Peng (MimicKit)
# Modified by [LocalAIVRLab] in 2026 for integration with Virt-A-Mate (VaM).
# Licensed under the Apache License, Version 2.0.

import json
import time
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation as R


class VaMUDPMixin:
    # Existing receiver wire order (19 CPs, XYZ + XYZW).
    _vam_cp_order = (
        'abdomen2Control', 'chestControl', 'headControl',
        'rHandControl', 'lHandControl', 'rFootControl', 'lFootControl',
        'rElbowControl', 'lElbowControl', 'rKneeControl', 'lKneeControl',
        'rArmControl', 'lArmControl', 'rThighControl', 'lThighControl',
        'rShoulderControl', 'lShoulderControl', 'rToeControl', 'lToeControl',
    )

    # Position-only leg extension. 1.0 disables the correction.
    _vam_leg_scale = 1.45 #1.32
    _vam_arm_scale = 1.32
    _vam_head_z_offset = -0.05  # Pelvis-local Z offset in meters.
    _vam_abdomen2_z_offset = 0.0  # Pelvis-local Z offset in meters.
    # Shoulder CP, elbow CP, hand CP (right / left).
    _vam_arm_cp_groups = ((15, 7, 3), (16, 8, 4))
    _vam_pelvis_body_name = 'pelvis'
    _vam_leg_cp_ids = (5, 6, 9, 10, 17, 18)

    # Contact-based whole-body height correction (UDP output only).
    _vam_contact_height_enabled = True
    _vam_height_tau = 0.40  # seconds, output height low-pass 0.08
    _vam_height_support_force = 20.0  # N, full contact confidence

    def _vam_height_offset(self, p, corrected, cp_support_z, dt):
        legacy = float(np.min(p[:, 2]) - np.min(corrected[:, 2]))
        if not self._vam_contact_height_enabled:
            return legacy
        target = legacy
        if cp_support_z is not None:
            weights = np.maximum(np.asarray(cp_support_z, dtype=np.float64), 0.0)
            total = float(weights.sum())
            if total > 1e-8:
                contact_offset = float(np.dot(weights, p[:, 2] - corrected[:, 2]) / total)
                confidence = np.clip(total / self._vam_height_support_force, 0.0, 1.0)
                target = legacy + confidence * (contact_offset - legacy)
        previous = getattr(self, '_vam_height_offset_prev', None)
        tau = float(self._vam_height_tau)
        if previous is None or tau <= 0.0:
            result = target
        else:
            alpha = -np.expm1(-max(float(dt), 0.0) / tau)
            result = previous + alpha * (target - previous)
        self._vam_height_offset_prev = result
        return result

    def _vam_extend_leg_positions(self, p, pelvis_pos, pelvis_quat, scale,
                                  cp_support_z=None, dt=1.0 / 30.0):
        arm_scale = float(self._vam_arm_scale)
        if not all(np.isfinite(v) and v > 0.0 for v in (scale, arm_scale)):
            raise ValueError('Invalid VaM limb scale')
        head_offset = float(self._vam_head_z_offset)
        if not np.isfinite(head_offset):
            raise ValueError('Invalid VaM head Z offset')
        abdomen2_offset = float(self._vam_abdomen2_z_offset)
        if not np.isfinite(abdomen2_offset):
            raise ValueError('Invalid VaM abdomen2 Z offset')
        if (scale == 1.0 and arm_scale == 1.0 and head_offset == 0.0
                and abdomen2_offset == 0.0):
            return p
        corrected = p.copy()
        pelvis_rot = R.from_quat(pelvis_quat)
        inv_rot = pelvis_rot.inv()
        if scale != 1.0:
            ids = np.asarray(self._vam_leg_cp_ids, dtype=np.intp)
            local = inv_rot.apply(p[ids] - pelvis_pos)
            local[:, 2] *= scale
            corrected[ids] = pelvis_pos + pelvis_rot.apply(local)
        if arm_scale != 1.0:
            for shoulder_id, elbow_id, hand_id in self._vam_arm_cp_groups:
                ids = np.array([elbow_id, hand_id], dtype=np.intp)
                origin = p[shoulder_id]
                local = inv_rot.apply(p[ids] - origin)
                # Extend only the component below the shoulder in pelvis-local Z.
                local[:, 2] += np.minimum(local[:, 2], 0.0) * (arm_scale - 1.0)
                corrected[ids] = origin + pelvis_rot.apply(local)
        if head_offset != 0.0:
            corrected[2] += pelvis_rot.apply([0.0, 0.0, head_offset])
        if abdomen2_offset != 0.0:
            corrected[0] += pelvis_rot.apply([0.0, 0.0, abdomen2_offset])
        # Apply height correction once, after all position corrections.
        corrected[:, 2] += self._vam_height_offset(p, corrected, cp_support_z, dt)
        return corrected

    def _vam_pos(self, pos):
        # Newton XYZ -> Unity XYZ; keep helper for other mixins.
        p = np.asarray(pos, dtype=np.float64)
        return np.array([-p[1], p[2], p[0]], dtype=np.float32) + self._vam_position_offset

    def _vam_init_retarget(self, char_id):
        path = Path(getattr(self, '_vam_calibration_path', None) or
                    Path(__file__).with_name('g1_vam.calibration.json'))
        with path.open('r', encoding='utf-8') as f:
            cal = json.load(f)
        c = np.asarray(cal['coordinate_conversion_unity_to_engine'], dtype=np.float64)
        expected = np.array([[0., 0., 1.], [-1., 0., 0.], [0., 1., 0.]])
        if c.shape != (3, 3) or not np.allclose(c, expected):
            raise ValueError('Unexpected calibration coordinate basis')
        names = list(self._engine.get_obj_body_names(char_id))
        index = {name: i for i, name in enumerate(names)}
        binds = [cal['cp_offsets'][cp] for cp in self._vam_cp_order]
        indices = np.array([index[b['body']] for b in binds], dtype=np.intp)
        offsets = np.asarray([b['position_local'] for b in binds], dtype=np.float64)
        quats = np.asarray([b['rotation_local_xyzw'] for b in binds], dtype=np.float64)
        if offsets.shape != (19, 3) or not np.isfinite(offsets).all():
            raise ValueError('Invalid CP position offsets')
        if quats.shape != (19, 4) or not np.isfinite(quats).all() or np.any(np.linalg.norm(quats, axis=1) < 1e-8):
            raise ValueError('Invalid CP rotation offsets')
        pelvis_id = index.get(self._vam_pelvis_body_name)
        self._vam_retarget = (char_id, c, indices, offsets, R.from_quat(quats), pelvis_id)
        # Share each body force across its mapped CPs, rather than counting it twice.
        self._vam_cp_body_counts = np.bincount(indices)[indices].astype(np.float64)
        self._vam_height_offset_prev = None
        print(f'[VaM UDP] g1_vam calibration loaded: {path} (19 CPs)', flush=True)

    def _vam_make_packet(self, char_id):
        cache = getattr(self, '_vam_retarget', None)
        if cache is None or cache[0] != char_id:
            self._vam_init_retarget(char_id)
        _, c, indices, offsets, bind_rot, pelvis_id = self._vam_retarget
        pos = np.asarray(self._engine.get_body_pos(char_id))
        quat = np.asarray(self._engine.get_body_rot(char_id))
        if pos.ndim == 3:
            pos = pos[0]
        if quat.ndim == 3:
            quat = quat[0]
        if pos.ndim != 2 or pos.shape[1] != 3 or quat.shape != (len(pos), 4):
            raise ValueError(f'Unexpected Newton body state shapes: {pos.shape}, {quat.shape}')
        # Same transform as the validated rig_check_newton.py; Warp uses XYZW.
        body_rot = R.from_quat(quat[indices])
        p = pos[indices] + body_rot.apply(offsets)
        scale = float(self._vam_leg_scale)
        if (scale != 1.0 or float(self._vam_arm_scale) != 1.0
                or float(self._vam_head_z_offset) != 0.0
                or float(self._vam_abdomen2_z_offset) != 0.0):
            if pelvis_id is None:
                raise ValueError(f'VaM pelvis body not found: {self._vam_pelvis_body_name}')
            cp_support_z = None
            dt = self._engine.get_timestep() if hasattr(self._engine, 'get_timestep') else 1.0 / 30.0
            if self._vam_contact_height_enabled and hasattr(self._engine, 'get_contact_forces'):
                forces = self._engine.get_contact_forces(char_id)
                # Use only the positive world-Z component; ignore X/Y.
                if forces.ndim == 3:
                    forces = forces[0]
                if tuple(forces.shape) == (len(pos), 3):
                    z = np.asarray(forces[:, 2])
                    z = np.where(np.isfinite(z), np.maximum(z, 0.0), 0.0)
                    cp_support_z = z[indices] / self._vam_cp_body_counts
            p = self._vam_extend_leg_positions(p, pos[pelvis_id], quat[pelvis_id], scale,
                                               cp_support_z, dt)
        rot = body_rot * bind_rot
        out = np.empty((19, 7), dtype='<f4')
        out[:, :3] = p @ c + self._vam_position_offset
        out[:, 3:] = R.from_matrix(c.T @ rot.as_matrix() @ c).as_quat()
        if not np.isfinite(out).all():
            raise ValueError('Nonfinite VaM packet')
        return out.tobytes()

    def _send_vam_udp(self):
        if self._vam_socket is None:
            return
        try:
            packet = self._vam_make_packet(self._get_char_id())
            self._vam_socket.sendto(packet, (self._vam_ip, self._vam_port))
        except Exception as exc:
            now = time.monotonic()
            if now - getattr(self, '_vam_udp_error_last', -1e10) >= 2.0:
                self._vam_udp_error_last = now
                print(f'[VaM UDP] Send error: {exc}', flush=True)
