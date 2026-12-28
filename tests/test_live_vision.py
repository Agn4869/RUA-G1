"""Offline image checks. No connection to any controller."""
import base64
import unittest
import numpy as np
import cv2
from agent.live_vision import inspect_frame, registered_depth


class VisionTest(unittest.TestCase):
    def setUp(self):
        image = np.zeros((240,320,3), np.uint8)
        image[90:150,70:110,2] = 200
        self.frame = dict(rgb_jpeg=base64.b64encode(cv2.imencode('.jpg',image)[1]),
                          stamp=1.,depth_stamp=1.01,rectification="native", K=np.eye(3).tolist(),
                          shape=[240,320],depth_f32le_m=base64.b64encode(np.full((240,320),.62,"<f4")))

    def test_registered(self):
        _,result = inspect_frame(self.frame)
        self.assertIn("0.62 m",result)

    def test_split_or_stale(self):
        for change in (dict(clock='split'),dict(registered=False),dict(depth_stamp=.4),
                       dict(rectification='uncorrected'),dict(shape=[240,319])):
            frame=dict(self.frame,**change)
            self.assertIsNone(registered_depth(frame,(240,320)))
            self.assertNotIn("0.62 m",inspect_frame(frame)[1])

    def test_blank(self):
        image=np.zeros((240,320,3),np.uint8)
        self.frame['rgb_jpeg']=base64.b64encode(cv2.imencode('.jpg',image)[1])
        self.assertIn('未找到',inspect_frame(self.frame)[1])
