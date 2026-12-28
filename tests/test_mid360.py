import base64
import struct
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "orin"))
import numpy as np
from g1_lidar import Lidar, ranges_mm


class TestCloud(unittest.TestCase):
    def test_read_only_distances(self):
        # Inverted G1 mount: raw negative Y is left. Exclude floor and torso.
        raw = np.array([[.15,0,0],[.4,0,1.26],[.4,0,-1],[1,0,0],[2,0,0],
                        [-1.2,0,0],[0,-.7,0],[0,1.3,0]])
        self.assertEqual(ranges_mm(raw),dict(front=1000,back=1200,left=700,right=1300))
        self.assertEqual(set(ranges_mm(raw[:3]).values()),{None})

    def test_cloud(self):
        reader = Lidar()
        self.assertIsNone(reader.snapshot())
        msg = NS(header=NS(stamp=NS(sec=1,nanosec=3),frame_id="livox_frame"),
                 fields=[NS(name=k,offset=i*4,datatype=7,count=1) for i,k in enumerate("xyz")],
                 height=2,width=2,point_step=22,row_step=46,is_bigendian=True,
                 data=list(struct.pack(">fff10xfff12x", 1,2,3,0,0,0) +
                           struct.pack(">fff10xfff12x", float("nan"),5,6,4,5,6)))
        with patch("g1_lidar.time.monotonic",return_value=1):
            reader.receive(msg)
            self.assertEqual(reader.snapshot()["point_count"],2)
            self.assertNotIn("xyz_f32le",reader.snapshot())
            self.assertIn("ranges_mm",reader.snapshot())
            self.assertEqual(base64.b64decode(reader.snapshot(True)["xyz_f32le"]),
                             struct.pack("<6f",1,2,3,4,5,6))
        with patch("g1_lidar.time.monotonic",return_value=2):
            reader.receive(msg)
            self.assertIsNone(reader.snapshot())
            with self.assertRaisesRegex(ValueError,"LIDAR_STALE"):
                reader.snapshot(True)
