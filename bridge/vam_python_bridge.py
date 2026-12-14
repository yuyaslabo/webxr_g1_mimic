"""MuJoCo WASM raw pose -> calibrated VaM retarget UDP 9998.

Auxiliary relays:
  VaM VR UDP 9999 -> WebSocket 'VRH1' (unchanged)
  VaM furniture UDP 9001 -> WebSocket 'ENV1' (unchanged)
  VaM contact-error UDP 9997 -> WebSocket 'VFC1' (unchanged; <57f payload)
  Web -> Bridge 'MVR2': MVR1 pose plus 31 body world-Z support forces (N).
  The Bridge only adjusts VaM output height; MuJoCo physics is unchanged.

The Browser must consume VFC1 and apply forces to its simulator; the Bridge
cannot inject physical forces into MuJoCo from this process.
"""
import asyncio
import json
import math
import socket
import struct
import sys
from pathlib import Path

import numpy as np
from websockets.asyncio.server import serve
from vam_udp_sender_original import VaMUDPMixin

BODY_COUNT = 31
DOF_COUNT = 29
NUM_FLOATS = BODY_COUNT * 7 + DOF_COUNT
SUPPORT_FLOATS = BODY_COUNT
MAGIC = b'MVR1'
MAGIC2 = b'MVR2'
INPUT_SIZE = 8 + NUM_FLOATS * 4
INPUT_SIZE2 = 8 + (NUM_FLOATS + SUPPORT_FLOATS) * 4
OUTPUT_SIZE = 19 * 7 * 4
CONTACT_PACKET_SIZE = 19 * 3 * 4

# Browser MVR1 body array order. Verified against G1 MJCF's 31-body traversal.
BODY_NAMES = (
    'pelvis',
    'left_hip_pitch_link', 'left_hip_roll_link', 'left_hip_yaw_link',
    'left_knee_link', 'left_ankle_pitch_link', 'left_ankle_roll_link',
    'right_hip_pitch_link', 'right_hip_roll_link', 'right_hip_yaw_link',
    'right_knee_link', 'right_ankle_pitch_link', 'right_ankle_roll_link',
    'waist_yaw_link', 'waist_roll_link', 'torso_link', 'head_link',
    'left_shoulder_pitch_link', 'left_shoulder_roll_link',
    'left_shoulder_yaw_link', 'left_elbow_link', 'left_wrist_roll_link',
    'left_wrist_pitch_link', 'left_wrist_yaw_link',
    'right_shoulder_pitch_link', 'right_shoulder_roll_link',
    'right_shoulder_yaw_link', 'right_elbow_link', 'right_wrist_roll_link',
    'right_wrist_pitch_link', 'right_wrist_yaw_link',
)
assert len(BODY_NAMES) == BODY_COUNT


class PoseEngine:
    """Minimal Newton-compatible array getters for the calibrated retargeter."""
    def __init__(self):
        self.pos = np.zeros((BODY_COUNT, 3), dtype=np.float64)
        self.rot = np.tile([0., 0., 0., 1.], (BODY_COUNT, 1))  # XYZW, not MVR1 WXYZ
        self.dofs = np.zeros(DOF_COUNT, dtype=np.float64)
        # Body-wise positive world-Z contact forces. For MVR1 these stay zero.
        self.contact_forces = np.zeros((BODY_COUNT, 3), dtype=np.float64)

    def get_obj_body_names(self, _char_id): return BODY_NAMES
    def get_body_pos(self, _char_id): return self.pos
    def get_body_rot(self, _char_id): return self.rot
    def get_dof_pos(self, _char_id): return self.dofs
    def get_timestep(self): return 1. / 30.
    def get_contact_forces(self, _char_id): return self.contact_forces



class Retarget(VaMUDPMixin):
    def __init__(self, dest_host, dest_port, calibration_path,
                 position_offset=(0., .06, 0.), leg_scale=1.45,
                 height_enabled=True, height_tau=0.40, support_force=20.0):
        self._engine = PoseEngine()
        self._vam_ip = dest_host
        self._vam_port = dest_port
        self._vam_calibration_path = str(calibration_path)
        self._vam_leg_scale = float(leg_scale)
        self._vam_contact_height_enabled = bool(height_enabled)
        self._vam_height_tau = float(height_tau)
        self._vam_height_support_force = float(support_force)
        self._vam_position_offset = np.asarray(position_offset, dtype=np.float32)
        self._vam_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.frames_v1 = self.frames_v2 = 0
        self.last_support_total = 0.0
        # Validate the user-supplied calibration once at startup, not on each frame.
        self._vam_init_retarget(0)

    def _get_char_id(self): return 0

    def process(self, frame):
        if not isinstance(frame, bytes) or len(frame) < 8:
            raise ValueError('invalid binary pose frame')
        tag = frame[:4]
        if tag == MAGIC:
            expected = INPUT_SIZE
            floats = NUM_FLOATS
        elif tag == MAGIC2:
            expected = INPUT_SIZE2
            floats = NUM_FLOATS + SUPPORT_FLOATS
        else:
            raise ValueError(f'unknown pose magic: {tag!r}')
        if len(frame) != expected or struct.unpack_from('<I', frame, 4)[0] != floats * 4:
            raise ValueError(f'invalid {tag!r} pose payload: expected {expected} bytes, got {len(frame)}')
        values = np.frombuffer(frame, dtype='<f4', offset=8)
        if not np.isfinite(values).all():
            raise ValueError('non-finite pose/support values')
        p = 0
        positions = values[p:p + BODY_COUNT * 3].reshape(BODY_COUNT, 3)
        p += BODY_COUNT * 3
        raw_quats = values[p:p + BODY_COUNT * 4].reshape(BODY_COUNT, 4)
        p += BODY_COUNT * 4
        lengths = np.linalg.norm(raw_quats, axis=1)
        if not np.all((lengths > .95) & (lengths < 1.05)):
            raise ValueError('invalid pose quaternion norms')
        dofs = values[p:p + DOF_COUNT]
        p += DOF_COUNT
        # Parse fully before committing. A bad packet must not perturb the filter.
        if tag == MAGIC2:
            support = values[p:p + SUPPORT_FLOATS]
            if len(support) != BODY_COUNT or np.any(support < 0.0):
                raise ValueError('invalid MVR2 contact support; expected 31 nonnegative world-Z forces')
            support = support.astype(np.float64, copy=True)
        else:
            support = np.zeros(BODY_COUNT, dtype=np.float64)
        self._engine.pos = positions
        self._engine.rot = raw_quats[:, [1, 2, 3, 0]]
        self._engine.dofs = dofs
        self._engine.contact_forces.fill(0.0)
        self._engine.contact_forces[:, 2] = support
        self.last_support_total = float(support.sum())
        payload = self._vam_make_packet(0)
        if len(payload) != OUTPUT_SIZE:
            raise ValueError('invalid UDP 9998 retarget payload length')
        self._vam_socket.sendto(payload, (self._vam_ip, self._vam_port))
        if tag == MAGIC2:
            self.frames_v2 += 1
        else:
            self.frames_v1 += 1


def load_config():
    install_dir = Path(sys.executable).resolve().parent if getattr(sys, 'frozen', False) else Path(__file__).resolve().parent
    config_path = install_dir / 'bridge_config.json'
    if not config_path.is_file():
        raise FileNotFoundError(f'Configuration file not found: {config_path}')
    try:
        config = json.loads(config_path.read_text(encoding='utf-8-sig'))
    except (OSError, json.JSONDecodeError) as exc:
        raise ValueError(f'Cannot read {config_path}: {exc}') from exc
    if not isinstance(config, dict):
        raise ValueError('bridge_config.json must be a JSON object')
    host = config.get('udp_host')
    if not isinstance(host, str) or not host.strip() or len(host) > 253:
        raise ValueError('bridge_config.json: udp_host must be a nonempty hostname or IP address')
    host = host.strip()
    try:
        socket.getaddrinfo(host, 9998, type=socket.SOCK_DGRAM)
    except socket.gaierror as exc:
        raise ValueError(f'Cannot resolve udp_host {host!r}: {exc}') from exc
    calibration_name = config.get('calibration_file', 'g1_vam.calibration.json')
    if not isinstance(calibration_name, str) or not calibration_name.strip():
        raise ValueError('calibration_file must be a nonempty path string')
    calibration = Path(calibration_name)
    if not calibration.is_absolute():
        calibration = install_dir / calibration
    if not calibration.is_file():
        raise FileNotFoundError(f'Calibration is required by the updated sender: {calibration}. Copy the correct Newton g1_vam.calibration.json here.')
    leg_scale = config.get('vam_leg_scale', 1.45)
    if isinstance(leg_scale, bool) or not isinstance(leg_scale, (int, float)) or not math.isfinite(leg_scale) or leg_scale <= 0:
        raise ValueError('bridge_config.json: vam_leg_scale must be a finite positive number')
    height_enabled = config.get('vam_contact_height_enabled', True)
    height_tau = config.get('vam_height_tau', 0.40)
    support_force = config.get('vam_height_support_force', 20.0)
    if not isinstance(height_enabled, bool):
        raise ValueError('vam_contact_height_enabled must be boolean')
    if any(isinstance(v, bool) or not isinstance(v, (int, float)) or
           not math.isfinite(v) or v <= 0.0 for v in (height_tau, support_force)):
        raise ValueError('vam_height_tau and vam_height_support_force must be finite positive numbers')
    print(f'[bridge] Config: {config_path} ; udp_host={host} ; vam_leg_scale={leg_scale} ; '
          f'contact_height={height_enabled} tau={height_tau}s full_force={support_force}N', flush=True)
    return host, calibration, float(leg_scale), height_enabled, float(height_tau), float(support_force)


async def main():
    ws_host, ws_port = '127.0.0.1', 8765
    udp_host, calibration, leg_scale, height_enabled, height_tau, support_force = load_config()
    udp_port = 9998
    bridge = Retarget(udp_host, udp_port, calibration, leg_scale=leg_scale,
                      height_enabled=height_enabled, height_tau=height_tau,
                      support_force=support_force)
    count = errors = vr_packets = furniture_packets = contact_packets = contact_invalid = 0
    clients = set()

    async def publish(payload):
        for peer in tuple(clients):
            try:
                await peer.send(payload)
            except Exception:
                clients.discard(peer)

    async def vr_listener():
        nonlocal vr_packets
        loop = asyncio.get_running_loop()
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.bind(('0.0.0.0', 9999))
        sock.setblocking(False)
        print('[VR] Listening on UDP 0.0.0.0:9999', flush=True)
        try:
            while True:
                payload, _ = await loop.sock_recvfrom(sock, 2048)
                if len(payload) != 92:
                    continue
                if not np.isfinite(np.frombuffer(payload, dtype='<f4')).all():
                    continue
                vr_packets += 1
                await publish(b'VRH1' + payload)
        finally:
            sock.close()

    async def furniture_listener():
        nonlocal furniture_packets
        loop = asyncio.get_running_loop()
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.bind(('0.0.0.0', 9001))
        sock.setblocking(False)
        print('[Furniture] UDP 0.0.0.0:9001 -> WebSocket ENV1 (pose only)', flush=True)
        try:
            while True:
                payload, _ = await loop.sock_recvfrom(sock, 65535)
                if len(payload) < 4 or len(payload) % 4:
                    continue
                n, = struct.unpack_from('<f', payload)
                if not np.isfinite(n) or n < 0 or n > 1000 or n != int(n) or len(payload) != 4 * (1 + 11 * int(n)):
                    continue
                furniture_packets += 1
                await publish(b'ENV1' + payload)
        finally:
            sock.close()

    async def contact_listener():
        nonlocal contact_packets, contact_invalid
        loop = asyncio.get_running_loop()
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.bind(('0.0.0.0', 9997))
        sock.setblocking(False)
        print('[Contact] UDP 0.0.0.0:9997 (<57f) -> WebSocket VFC1 (19 CP x XYZ)', flush=True)
        try:
            while True:
                payload, _ = await loop.sock_recvfrom(sock, 2048)
                if (len(payload) != CONTACT_PACKET_SIZE or
                        not np.isfinite(np.frombuffer(payload, dtype='<f4')).all() or
                        np.max(np.abs(np.frombuffer(payload, dtype='<f4'))) > 2.0):
                    contact_invalid += 1
                    continue
                contact_packets += 1
                await publish(b'VFC1' + payload)
        finally:
            sock.close()

    async def handler(ws):
        nonlocal count, errors
        clients.add(ws)
        print('[bridge] WebSocket connected', flush=True)
        try:
            async for packet in ws:
                if not isinstance(packet, bytes):
                    errors += 1
                    continue
                try:
                    bridge.process(packet)
                    count += 1
                except ValueError as e:
                    errors += 1
                    if errors <= 5 or errors % 100 == 0:
                        print('[bridge] bad frame:', e, flush=True)
        finally:
            clients.discard(ws)
            print('[bridge] disconnected', flush=True)

    async def statistics():
        nonlocal count, errors
        last = 0
        while True:
            await asyncio.sleep(5)
            print(f'[bridge] frames={count} (+{count-last}/5s), MVR2={bridge.frames_v2}, MVR1={bridge.frames_v1}, '
                  f'support_Z={bridge.last_support_total:.1f}N, VaM_height_offset={float(getattr(bridge, "_vam_height_offset_prev", 0.0) or 0.0):+.3f}m, '
                  f'invalid={errors}, VR={vr_packets}, Furniture={furniture_packets}, VFC1={contact_packets}, '
                  f'VFC1_invalid={contact_invalid}, UDP={udp_host}:{udp_port}', flush=True)
            last = count

    print(f'[bridge] raw pose ws://{ws_host}:{ws_port} -> calibrated retarget -> udp://{udp_host}:{udp_port}', flush=True)
    async with serve(handler, ws_host, ws_port, max_size=INPUT_SIZE2, compression=None):
        tasks = [asyncio.create_task(fn()) for fn in (statistics, vr_listener, furniture_listener, contact_listener)]
        try:
            await asyncio.Future()
        finally:
            for task in tasks:
                task.cancel()
            await asyncio.gather(*tasks, return_exceptions=True)

if __name__ == '__main__':
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        pass
