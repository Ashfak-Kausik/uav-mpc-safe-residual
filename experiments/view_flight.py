"""Watch the nominal MPC fly in the MuJoCo viewer. Each flight is computed first with src.faults.fly_fault() and
configs/phase3_nominal.toml; the window then only replays the logged states, at real speed, looping until it is closed.

  python experiments/view_flight.py                      all flights
  python experiments/view_flight.py delay20 delay30      only these
  python experiments/view_flight.py mass20 mass20_oracle the same fault without and with the oracle correction
  python experiments/view_flight.py --slow 4             four times slower
  python experiments/view_flight.py --pictures DIR       no window: one picture per flight into DIR

Keys: SPACE pauses, RIGHT ARROW goes to the next flight.
Green line: the planned path. Green ball: where the drone should be now. Orange line: where it has really been.

With a miniconda-based Python put LD_PRELOAD=/usr/lib/x86_64-linux-gnu/libstdc++.so.6 in front, and clear PYTHONPATH.
"""
import argparse
import multiprocessing as mp
import pathlib
import struct
import time
import zlib

import mujoco
import numpy as np

from phase3_common import CONFIG, design_from, flight_from, start_offset, start_state
from src.closed_loop import score
from src.faults import Fault, fly_fault
from src.nominal_mpc import NominalMPC
from src.oracle import Oracle, Shift
from src.plant import POS, QUAT
from src.sim_mujoco import MODEL_XML, build_model

# name: (plan in the configuration, text on screen, fault of the plant (entry 07), start offset, stop at this error [m])
STOP = CONFIG["sim"]["stop_position_error"]
FLIGHTS = {
    "hover": ("hover", "no fault", Fault(), False, STOP),
    "figure8": ("figure8", "no fault", Fault(), False, STOP),
    "circle": ("circle", "no fault", Fault(), False, STOP),
    "line": ("line", "no fault", Fault(), False, STOP),
    "mass10": ("figure8", "+10 % mass", Fault(mass=1.1), False, STOP),
    "mass20": ("figure8", "+20 % mass", Fault(mass=1.2), False, STOP),
    "delay20": ("figure8", "20 ms injected delay", Fault(delay=0.020), False, STOP),
    "delay30": ("hover", "30 ms injected delay, 1 mm start offset", Fault(delay=0.030), True, 1.0),
    # Phase 4A
    "drag4": ("figure8", "drag x4", Fault(drag=4), False, STOP),
    "drag16": ("line", "drag x16, tilt limit active", Fault(drag=16), False, STOP),
    "lag2": ("figure8", "motor lag x2", Fault(lag=2.0), False, STOP),
    "lag015": ("hover", "motor lag x0.15: unstable, held by the limits", Fault(lag=0.15), True, 1.0),
    "worst": ("figure8", "+20 % mass, drag x4, lag x1.5, 20 ms delay", Fault(1.2, 4, 1.5, 0.020), False, STOP),
    # Phase 4B: with the oracle correction (src/oracle.py). The green line stays the plan, not the shifted target
    "mass20_oracle": ("figure8", "+20 % mass, ORACLE", Fault(mass=1.2), False, STOP),
    "drag4_oracle": ("figure8", "drag x4, ORACLE", Fault(drag=4), False, STOP),
    "lag2_oracle": ("tilted_circle", "motor lag x2, ORACLE", Fault(lag=2.0), False, STOP),
    "ceiling_oracle": ("tilted_circle", "+20 % mass, ORACLE, thrust ceiling active", Fault(mass=1.2), False, STOP),
}
# Interior values in mm: (what, value, half a unit of its last digit). First three rows: experiments/phase3c_results.md,
# exact_full. Last row: experiments/phase4a_points.md
EXPECTED = {"hover": ("rms", 0.0, 5e-4), "figure8": ("rms", 0.065, 5e-4), "circle": ("rms", 0.019, 5e-4),
            "line": ("rms", 0.0012, 5e-5), "mass10": ("mean z", -53.58, 5e-3), "mass20": ("mean z", -107.16, 5e-3),
            "delay20": ("paired", 0.789, 5e-4),
            "drag4": ("rms", 38.659, 5e-4), "drag16": ("rms", 517.932, 5e-4), "lag2": ("paired", 2.051, 5e-4),
            "worst": ("paired", 109.804, 5e-4),
            "mass20_oracle": ("rms", 1.064, 5e-4), "drag4_oracle": ("rms", 1.975, 5e-4),                        # phase4b_results.md
            "lag2_oracle": ("rms", 0.281, 5e-4), "ceiling_oracle": ("rms", 73.863, 5e-4)}
GREEN, BALL, ORANGE = (0.1, 0.8, 0.2, 1.0), (0.1, 1.0, 0.2, 0.6), (1.0, 0.5, 0.0, 1.0)
KEY_SPACE, KEY_RIGHT = 32, 262                                       # GLFW key codes
LOST_TILT = np.radians(60)                                           # in a run that ends at the error limit


# --- the flights --------------------------------------------------------------------------------------------------

def compute(name):
    kind, _, fault, offset, stop = FLIGHTS[name]
    plan, duration = flight_from(CONFIG, kind)
    if offset:
        duration = 12.0                                              # as the delay runs of phase3_common
    x0 = start_state(plan, start_offset() if offset else (0, 0, 0))
    correction = None
    if name.endswith("_oracle"):
        oracle = Oracle(fault, round(duration / CONFIG["mpc"]["dt"]))
        correction = Shift(oracle.correction(oracle.loop.fly(plan, oracle.n)))
    return name, fly_fault(NominalMPC(design_from(CONFIG)), plan, duration, fault, x0, h=CONFIG["sim"]["h"], correction=correction, stop_position_error=stop)


def report(name, logs):
    """Print the summary of a flight. Returns False if it disagrees with the recorded results."""
    log = logs[name]
    s = score(log)
    text = f"{name:8s} {FLIGHTS[name][1]}: largest error {s['max'] * 1e3:.3f} mm, largest tilt {np.degrees(s['tilt_max']):.1f} deg"
    if log.diverged:
        over = np.flatnonzero(log.tilt > LOST_TILT)
        when = f"tilt beyond {np.degrees(LOST_TILT):.0f} deg at {log.t[over[0]]:.2f} s, " if len(over) else ""
        text += f", LOST CONTROL: {when}{FLIGHTS[name][4]:.0f} m of error at {log.t[-1] + CONFIG['mpc']['dt']:.2f} s"
    else:
        text += ", not lost to the end"
    if name not in EXPECTED:
        print(text)
        return True
    head, tail = CONFIG["score"]["head"], CONFIG["score"]["tail"]
    what, value, tolerance = EXPECTED[name]
    if what == "paired":                                             # path with the delay minus path without it
        dt = CONFIG["mpc"]["dt"]
        d = (log.error - logs["figure8"].error)[round(head / dt):len(log.t) - round(tail / dt)]
        got = 1e3 * np.sqrt(np.mean(np.sum(d**2, axis=1)))
    else:
        inner = score(log, head, tail)
        got = 1e3 * (inner["rms"] if what == "rms" else inner["mean_axis"][2])
    ok = abs(got - value) <= tolerance * 1.001
    print(f"{text}\n         interior {what} {got:.4f} mm, recorded {value} mm: {'agrees' if ok else 'DISAGREES'}")
    return ok


# --- drawing ------------------------------------------------------------------------------------------------------

def scene_model():
    """The simulator's vehicle with the floor and lights of the Menagerie scene. It is only posed, never stepped."""
    model = build_model(mujoco.MjSpec.from_file(str(MODEL_XML.with_name("scene.xml"))))
    model.vis.global_.offwidth, model.vis.global_.offheight = 960, 600
    return model


class Replay:
    """One logged flight, ready to be drawn at any time t."""

    def __init__(self, name, log, model):
        self.name, self.log, self.end = name, log, log.t[-1]
        self.flown, self.plan = log.state[:, POS], log.reference[:, :3]
        points = np.vstack([self.plan, self.flown])
        self.azimuth, self.elevation = 100.0, -25.0
        self.lookat = (points.min(axis=0) + points.max(axis=0)) / 2
        a, e = np.radians(self.azimuth), np.radians(self.elevation)
        ahead = np.array([np.cos(e) * np.cos(a), np.cos(e) * np.sin(a), np.sin(e)])
        right = np.array([np.sin(a), -np.cos(a), 0.0])
        up = np.cross(right, ahead)
        # Nearest distance at which every point, with room for the drone, lies in the middle part of the picture.
        half = np.tan(np.radians(model.vis.global_.fovy) / 2)
        r, room = points - self.lookat, 0.09
        need = np.maximum((np.abs(r @ up) + room) / (0.66 * half), (np.abs(r @ right) + room) / (0.85 * half * 1.5))
        self.distance = max(0.45, (need - r @ ahead).max())
        # A path too long to fit with a visible drone: the camera travels along, halfway between the planned point and
        # the drone, and far enough away to show both.
        self.follow = self.distance > 3.0
        if self.follow:
            self.distance = max(0.9, 1.8 * np.linalg.norm(self.flown - self.plan, axis=1).max())
        self.width = 0.0012 * self.distance

    def aim(self, cam, target):
        cam.type = mujoco.mjtCamera.mjCAMERA_FREE
        if self.follow:
            self.lookat = target
        cam.lookat[:], cam.distance, cam.azimuth, cam.elevation = self.lookat, self.distance, self.azimuth, self.elevation

    def pose(self, model, data, t):
        """Put the vehicle where the log has it at t, between samples by interpolation."""
        s, dt = self.log.state, self.log.t[1] - self.log.t[0]
        i = min(int(t / dt), len(s) - 2)
        w = min(t / dt - i, 1.0)
        q0, q1 = s[i, QUAT], s[i + 1, QUAT]
        q = (1 - w) * q0 + w * (q1 if q0 @ q1 >= 0 else -q1)
        data.qpos[:3], data.qpos[3:7] = (1 - w) * s[i, POS] + w * s[i + 1, POS], q / np.linalg.norm(q)
        mujoco.mj_forward(model, data)
        return i, (1 - w) * self.plan[i] + w * self.plan[i + 1], data.qpos[:3].copy()

    def draw(self, scn, i, target, here):
        """Append the planned path, the ball and the flown path so far to the scene."""
        every = max(1, len(self.plan) // 300)
        planned = np.vstack([self.plan[::every], self.plan[-1]])
        flown = np.vstack([self.flown[:i + 1:every], here])
        for path, colour, width in ((planned, GREEN, self.width), (flown, ORANGE, 1.6 * self.width)):   # flown on top
            for a, b in zip(path[:-1], path[1:]):
                if np.linalg.norm(b - a) > 1e-7 and scn.ngeom < scn.maxgeom:
                    g = self._geom(scn, mujoco.mjtGeom.mjGEOM_CAPSULE, np.zeros(3), colour)
                    mujoco.mjv_connector(g, mujoco.mjtGeom.mjGEOM_CAPSULE, width, a, b)
        self._geom(scn, mujoco.mjtGeom.mjGEOM_SPHERE, np.full(3, max(0.012, 0.008 * self.distance)), BALL, target)

    @staticmethod
    def _geom(scn, kind, size, colour, pos=(0, 0, 0)):
        g = scn.geoms[scn.ngeom]
        mujoco.mjv_initGeom(g, kind, size, np.asarray(pos, float), np.eye(3).reshape(-1), np.asarray(colour, np.float32))
        scn.ngeom += 1
        return g

    def text(self, t, paused=False, slow=1.0):
        error = np.linalg.norm(self.log.error[min(int(round(t / (self.log.t[1] - self.log.t[0]))), len(self.log.t) - 1)])
        lines = [f"{self.name}: {FLIGHTS[self.name][1]}", f"t = {t:.1f} s   error {error * 1e3:.2f} mm"]
        if self.log.diverged and t >= self.end:
            lines.append("LOST CONTROL (replay stops here)")
        if slow != 1:
            lines.append(f"{slow:g} times slower")
        if paused:
            lines.append("PAUSED")
        return "\n".join(lines)


def write_png(path, image):
    h, w, _ = image.shape
    chunk = lambda tag, d: struct.pack(">I", len(d)) + tag + d + struct.pack(">I", zlib.crc32(tag + d))
    raw = b"".join(b"\0" + row.tobytes() for row in image)
    path.write_bytes(b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 2, 0, 0, 0))
                     + chunk(b"IDAT", zlib.compress(raw)) + chunk(b"IEND", b""))


def pictures(replays, model, folder):
    folder.mkdir(parents=True, exist_ok=True)
    data, cam = mujoco.MjData(model), mujoco.MjvCamera()
    with mujoco.Renderer(model, 600, 960) as renderer:
        for replay in replays:
            t = replay.end if replay.log.diverged else 0.8 * replay.end
            where = replay.pose(model, data, t)
            replay.aim(cam, (where[1] + where[2]) / 2)
            renderer.update_scene(data, cam)
            replay.draw(renderer.scene, *where)
            image = renderer.render()                                # then the same text as in the window, on top
            mujoco.mjr_overlay(mujoco.mjtFont.mjFONT_NORMAL, mujoco.mjtGridPos.mjGRID_TOPLEFT, renderer._rect,
                               replay.text(t), "", renderer._mjr_context)
            mujoco.mjr_readPixels(image, None, renderer._rect, renderer._mjr_context)
            write_png(folder / f"{replay.name}.png", np.flipud(image))
            print(f"{replay.name}: t = {t:.2f} s, camera at {replay.distance:.2f} m; {replay.text(t)!r}")


def window(replays, model, slow):
    import mujoco.viewer
    data = mujoco.MjData(model)
    state = {"paused": False, "next": False}

    def on_key(key):
        if key == KEY_SPACE:
            state["paused"] = not state["paused"]
        elif key == KEY_RIGHT:
            state["next"] = True

    replays[0].pose(model, data, 0.0)
    with mujoco.viewer.launch_passive(model, data, key_callback=on_key, show_left_ui=False, show_right_ui=False) as v:
        print("viewer open: SPACE pauses, RIGHT ARROW goes to the next flight, close the window to stop", flush=True)
        while v.is_running():
            for replay in replays:
                print(f"playing {replay.name}", flush=True)
                state["next"] = False
                with v.lock():
                    replay.aim(v.cam, replay.plan[0])
                t, before, hold = 0.0, time.perf_counter(), 1.5       # hold: seconds the last picture stays
                while v.is_running() and not state["next"] and t < replay.end + hold / slow:
                    now = time.perf_counter()
                    t += 0.0 if state["paused"] else (now - before) / slow
                    before, shown = now, min(t, replay.end)
                    with v.lock():
                        where = replay.pose(model, data, shown)
                        v.user_scn.ngeom = 0
                        replay.draw(v.user_scn, *where)
                        if replay.follow:                            # otherwise the mouse can move the camera freely
                            v.cam.lookat[:] = (where[1] + where[2]) / 2
                    v.set_texts((mujoco.mjtFontScale.mjFONTSCALE_150, mujoco.mjtGridPos.mjGRID_TOPLEFT,
                                 replay.text(shown, state["paused"], slow), ""))
                    v.sync()
                    time.sleep(max(0.0, 1 / 60 - (time.perf_counter() - now)))
                if not v.is_running():
                    break
    print("viewer closed", flush=True)


def main():
    parser = argparse.ArgumentParser(description="Replay flights of the nominal MPC in the MuJoCo viewer.")
    parser.add_argument("flights", nargs="*", metavar="flight", help="any of: " + ", ".join(FLIGHTS) + " (default: all)")
    parser.add_argument("--slow", type=float, default=1.0, help="play this many times slower than real time")
    parser.add_argument("--pictures", type=pathlib.Path, help="write one picture per flight here instead of a window")
    args = parser.parse_args()
    unknown = [n for n in args.flights if n not in FLIGHTS]
    if unknown or args.slow <= 0:
        parser.error(f"unknown flight {unknown[0]!r}" if unknown else "--slow must be positive")
    names = args.flights or list(FLIGHTS)
    needed = names + (["figure8"] if any(EXPECTED.get(n, " ")[0] == "paired" for n in names) and "figure8" not in names else [])
    print(f"computing {len(needed)} flights with feedforward = {CONFIG['mpc']['feedforward']} ...", flush=True)
    with mp.Pool(min(4, len(needed))) as pool:
        logs = dict(pool.map(compute, needed, chunksize=1))
    if not all([report(name, logs) for name in names]):
        raise SystemExit("STOP: the flights do not agree with phase3c_results.md, phase4a_points.md and phase4b_results.md in experiments/")
    model = scene_model()
    replays = [Replay(name, logs[name], model) for name in names]
    if args.pictures:
        pictures(replays, model, args.pictures)
    else:
        window(replays, model, args.slow)


if __name__ == "__main__":
    main()
