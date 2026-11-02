import sys, mujoco, imageio, numpy as np
from build_model import build, set_initial
model, info = build(with_step=False)
d = mujoco.MjData(model); set_initial(model, d, info)
r = mujoco.Renderer(model, 600, 800)
cam = mujoco.MjvCamera(); cam.lookat[:] = [0.0, 0, 0.1]; cam.distance = 0.55
imgs = []
for az, el in ((-90, 0), (-130, -20)):
    cam.azimuth, cam.elevation = az, el
    r.update_scene(d, cam); imgs.append(r.render())
imageio.imwrite(sys.argv[1], np.hstack(imgs))
