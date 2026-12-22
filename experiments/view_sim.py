"""Watch the open-loop command-response cases of the MuJoCo interface (no controller: fixed commands, then a reset).

  python experiments/view_sim.py            interactive window, loops until closed
  python experiments/view_sim.py out.png    offscreen contact sheet: start (top) and end (bottom) of each case

With a miniconda-based Python the graphics driver may fail to load (GLIBCXX not found). Then put
LD_PRELOAD=/usr/lib/x86_64-linux-gnu/libstdc++.so.6 in front; the offscreen mode may also need MUJOCO_GL=egl.
"""
import sys, time, pathlib
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
import mujoco, numpy as np
from src import params as P
from src.mixer import thrusts_from_wrench
from src.plant import QUAT, hover_state
from src.sim_mujoco import MODEL_XML, MujocoSim, build_model

W = P.m * P.g
def start(axis=None, angle=0.0):
    x = hover_state((0, 0, 0.6))
    if axis is not None: x[QUAT] = np.r_[np.cos(angle/2), np.sin(angle/2)*np.eye(3)[axis]]
    return x
cmd = lambda T=W, tau=(0, 0, 0): thrusts_from_wrench(np.r_[T, tau])
CASES = [("HOVER: holds position", start(), cmd()),
         ("PITCH +0.05 rad (nose down): moves to +x, red axis", start(1, .05), cmd()),
         ("ROLL +0.05 rad (left side up): moves to -y, away from green axis", start(0, .05), cmd()),
         ("COLLECTIVE +3%: climbs", start(), cmd(1.03*W)),
         ("YAW torque +2e-5 N m: nose turns left (counter-clockwise from above)", start(), cmd(tau=(0, 0, 2e-5)))]
SECONDS = 2.0

sim = MujocoSim()
sim.model = build_model(mujoco.MjSpec.from_file(str(MODEL_XML.with_name("scene.xml"))))   # adds floor and lights
sim.data = mujoco.MjData(sim.model)

def view(cam, opt):
    cam.lookat[:] = [0.2, -0.2, 0.6]; cam.distance = 2.0; cam.azimuth = 135; cam.elevation = -25
    opt.frame = mujoco.mjtFrame.mjFRAME_BODY

if len(sys.argv) > 1:
    cam, opt = mujoco.MjvCamera(), mujoco.MjvOption(); view(cam, opt); rows = []
    with mujoco.Renderer(sim.model, 360, 480) as r:
        for name, x0, u in CASES:
            sim.reset(x0); mujoco.mj_forward(sim.model, sim.data); r.update_scene(sim.data, cam, opt); a = r.render().copy()
            for _ in range(int(SECONDS/P.h)): x = sim.step(u)
            mujoco.mj_forward(sim.model, sim.data); r.update_scene(sim.data, cam, opt); rows.append(np.vstack([a, r.render()]))
            print(f"{name}\n   end p = {x[:3].round(3)}, q = {x[6:10].round(3)}")
    import struct, zlib
    im = np.hstack(rows); h, w, _ = im.shape
    ch = lambda t, d: struct.pack(">I", len(d)) + t + d + struct.pack(">I", zlib.crc32(t + d))
    raw = b"".join(b"\0" + row.tobytes() for row in im)
    open(sys.argv[1], "wb").write(b"\x89PNG\r\n\x1a\n" + ch(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 2, 0, 0, 0))
                                  + ch(b"IDAT", zlib.compress(raw)) + ch(b"IEND", b""))
else:
    import mujoco.viewer
    with mujoco.viewer.launch_passive(sim.model, sim.data) as v:
        with v.lock(): view(v.cam, v.opt)
        print("viewer open", flush=True)
        while v.is_running():
            for name, x0, u in CASES:
                with v.lock(): sim.reset(x0); mujoco.mj_forward(sim.model, sim.data)
                if hasattr(v, "set_texts"):
                    v.set_texts((mujoco.mjtFontScale.mjFONTSCALE_150, mujoco.mjtGridPos.mjGRID_TOPLEFT, name, ""))
                v.sync(); print(name, flush=True); time.sleep(1.0)
                t0 = time.time(); n = 0
                while v.is_running() and n < SECONDS/P.h:
                    with v.lock():
                        while n < min((time.time()-t0)/P.h, SECONDS/P.h): sim.step(u); n += 1
                    v.sync(); time.sleep(1/60)
                time.sleep(0.7)
                if not v.is_running(): break
    print("viewer closed", flush=True)
