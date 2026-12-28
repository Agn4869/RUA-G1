"""Calibrated simulation sensors, independent of the orbit viewer."""
import mujoco as mj
import numpy as np


class HeadCamera:
    def __init__(self, model):
        self.renderer = mj.Renderer(model, 360, 636)
        self.options = mj.MjvOption()
        self.options.geomgroup[3:] = 0
        cam = model.camera("head_rgbd")
        self.camera_id = cam.id
        self.origin = None
        self.rotation = None
        self.focal = 180 / np.tan(np.deg2rad(cam.fovy[0]) / 2)
        az, el = np.meshgrid(np.linspace(-np.pi, np.pi, 144, endpoint=False),
                             np.linspace(-1.38, .16, 40))
        self.rays = np.stack((np.cos(el)*np.cos(az), np.cos(el)*np.sin(az),
                              np.sin(el)), axis=-1).reshape(-1, 3)

    def scan(self, model, data):
        """Virtual 360° scanner near the head. XYZ axes follow the fixed pelvis."""
        mount = data.body("mid360_link").xpos.copy()
        n = len(self.rays)
        ids, dist = np.empty(n, np.int32), np.empty(n)
        mj.mj_multiRay(model, data, mount, self.rays.ravel(), self.options.geomgroup,
                       True, model.body("head_link").id, ids, dist, None, n, 50.)
        hit = (ids >= 0) & (dist > .05) & np.isfinite(dist)
        return self.rays[hit] * dist[hit, None], mount[2] + .805

    def capture(self, data):
        self.origin = data.cam_xpos[self.camera_id].copy()
        self.rotation = data.cam_xmat[self.camera_id].reshape(3, 3).copy()
        r = self.renderer
        r.update_scene(data, camera="head_rgbd", scene_option=self.options)
        rgb = r.render()
        r.enable_depth_rendering()
        try:
            depth = r.render()
        finally:
            r.disable_depth_rendering()
        return rgb, depth
