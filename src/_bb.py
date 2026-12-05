
import sys
sys.path.insert(0, r"D:/UsingData/DataOnlyInEnglish/DSH/biobuzz-sim/src")
import mujoco, numpy as np
from PIL import Image
from biobuzz_sim.physics.mj_match import MjMatch
m = MjMatch(seed=0, visuals=True, field_collision=True, with_robots=False)
m.build()
w = m
for i in range(w.model.nmat):
    w.model.mat_rgba[i] = [0,0,0,0]
for i in range(w.model.nmat):
    n = mujoco.mj_id2name(w.model, mujoco.mjtObj.mjOBJ_MATERIAL, i) or ''
    if n == "mat_field_0":
        w.model.mat_rgba[i] = [0.188,0.188,0.188,1.0]
r = mujoco.Renderer(w.model, 520, 700)
cam = mujoco.MjvCamera(); cam.distance, cam.elevation, cam.azimuth = 1.1, -5, -70
cam.lookat[:] = [-0.324, 0.0, 1.15]
r.update_scene(w.data, camera=cam)
r.scene.flags[mujoco.mjtRndFlag.mjRND_CULL_FACE] = 0
Image.fromarray(r.render().copy()).save(r"D:/UsingData/DataOnlyInEnglish/DSH/biobuzz-sim/_b2.png")
print("OK")
