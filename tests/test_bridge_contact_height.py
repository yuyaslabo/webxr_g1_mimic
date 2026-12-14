import sys
import struct
import unittest
from pathlib import Path
from unittest.mock import Mock

import numpy as np

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'bridge'))
import vam_python_bridge as m

class BridgeHeightTests(unittest.TestCase):
    def make_bridge(self):
        r=m.Retarget.__new__(m.Retarget)
        r._engine=m.PoseEngine()
        r._vam_socket=Mock()
        r._vam_ip='127.0.0.1';r._vam_port=9998
        r.frames_v1=r.frames_v2=0;r.last_support_total=0
        r._vam_make_packet=Mock(return_value=b'\0'*m.OUTPUT_SIZE)
        return r

    def test_mvr2_cross_language(self):
        payload=(ROOT/'tests'/'_mvr2_fixture.bin').read_bytes()
        r=self.make_bridge()
        r.process(payload)
        self.assertEqual(r.frames_v2,1)
        self.assertEqual(r.frames_v1,0)
        self.assertAlmostEqual(r.last_support_total,32)
        self.assertAlmostEqual(r._engine.contact_forces[3,2],32)
        self.assertAlmostEqual(r._engine.pos[0,2],.7,places=5)
        self.assertEqual(r._vam_socket.sendto.call_count,1)

    def test_legacy_mvr1_stays_supported(self):
        payload=(ROOT/'tests'/'_mvr2_fixture.bin').read_bytes()
        numbers=np.frombuffer(payload, dtype='<f4',offset=8)[:m.NUM_FLOATS]
        old=b'MVR1'+struct.pack('<I',m.NUM_FLOATS*4)+numbers.tobytes()
        r=self.make_bridge()
        r.process(old)
        self.assertEqual(r.frames_v1,1)
        self.assertEqual(float(r._engine.contact_forces.sum()),0)

    def test_invalid_packet_does_not_mutate_state(self):
        payload=bytearray((ROOT/'tests'/'_mvr2_fixture.bin').read_bytes())
        r=self.make_bridge()
        r.process(bytes(payload))
        before=r._engine.contact_forces.copy()
        # Support values are nonnegative, so -1 is invalid.
        struct.pack_into('<f',payload,8+m.NUM_FLOATS*4,-1.0)
        with self.assertRaises(ValueError):r.process(bytes(payload))
        np.testing.assert_array_equal(r._engine.contact_forces,before)

    def test_newton_height_weighted_offset_and_tau(self):
        r=self.make_bridge()
        r._vam_contact_height_enabled=True
        r._vam_height_tau=.40
        r._vam_height_support_force=20
        p=np.zeros((19,3)); corrected=np.zeros((19,3))
        p[5,2]=.25;corrected[5,2]=.05
        # Without support the legacy minimum means a zero offset.
        r._vam_height_offset_prev=0.0
        weights=np.zeros(19); weights[5]=20
        target=r._vam_height_offset(p,corrected,weights,1/30)
        self.assertAlmostEqual(target,.20*(1-np.exp(-(1/30)/.40)),places=6)
        # Disabled correction yields legacy behaviour rather than blending.
        r._vam_contact_height_enabled=False
        self.assertEqual(r._vam_height_offset(p,corrected,weights,1/30),0)

if __name__=='__main__':unittest.main()
