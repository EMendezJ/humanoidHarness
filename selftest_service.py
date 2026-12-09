"""Robot service test, without the API: the selftest_sim.py oracle, but every call goes through
robot_service.py in its own process, plus the service's own checks.

  1. Pick and place: the oracle points at each object and a free spot of the tray (same scenes and
     seeds as selftest_sim.py) and checks that every object ends up in the tray.
  2. Operator switch: with <operator-dir>/armed missing, a motion is refused with code "disarmed".
  3. Stop: a "stop" on the control port in the middle of a pick returns "stopped", and the arms stay still.
  4. Bad arguments: a pixel outside the image returns "bad_request" and moves nothing.

    MUJOCO_GL=egl python selftest_service.py [--seeds 2] [--scenes lata_caja] [--backend sim|fake]
"""
import argparse
import json
import os
import signal
import subprocess
import sys
import tempfile
import threading
import time

import numpy as np

from kinematics import G1Kinematics, project
from robot_service import ToolError
from robot_sim import SCENES, TRAY_XY, TRAY_HALF
from service_client import ServiceClient

HERE = os.path.dirname(os.path.abspath(__file__))
SPOTS = [(-0.025, -0.045), (0.022, 0.03)]     # a free spot in the tray per object, as in selftest_sim


class Service:
    """robot_service.py in a child process, armed through its operator folder."""

    def __init__(self, port, backend, scene, seed, speed, extra=(), armed=True):
        self.op_dir = tempfile.mkdtemp(prefix="hh_operator_")
        if armed:
            open(os.path.join(self.op_dir, "armed"), "w").close()
        cmd = [sys.executable, os.path.join(HERE, "robot_service.py"), "--backend", backend, "--port", str(port),
               "--speed", str(speed), "--operator-dir", self.op_dir, "--auto", "--unattended", *extra]
        if backend == "sim":
            cmd += ["--scene", scene, "--seed", str(seed)]
        self.fake = None
        if backend == "fake":
            self.fake = subprocess.Popen([sys.executable, os.path.join(HERE, "fake_g1.py"), "--scene", scene], cwd=HERE)
        self.proc = subprocess.Popen(cmd, cwd=HERE, stdout=subprocess.DEVNULL)
        t0 = time.time()
        while True:
            try:
                self.client = ServiceClient("127.0.0.1", port, client="selftest", control_timeout_ms=1000)
                break
            except ToolError:
                if self.proc.poll() is not None or time.time() - t0 > 120:
                    self.close()
                    raise RuntimeError("robot_service.py no arrancó")
                time.sleep(0.5)

    def disarm(self):
        os.remove(os.path.join(self.op_dir, "armed"))

    def close(self):
        for p in (self.proc, self.fake):
            if p is None or p.poll() is not None:
                continue
            p.send_signal(signal.SIGINT)
            try:
                p.wait(15)
            except subprocess.TimeoutExpired:
                p.kill()


def truth(svc, cam_port=55600):
    if svc.client.backend == "sim":
        text, _ = svc.client.call("sim_objects")
        return {k: np.array(v) for k, v in json.loads(text).items()}
    from selftest_dds import objects
    return objects(cam_port)


def pick_and_place(svc, kin, grasp):
    c = svc.client
    K = np.array(json.loads(c.call("camera_info")[0])["K"])
    results = []
    for (name, p), (dx, dy) in zip(truth(svc).items(), SPOTS):
        u, v = project(kin.pelvis_to_cam(p), K)
        tu, tv = project(kin.pelvis_to_cam(np.array([TRAY_XY[0] + dx, TRAY_XY[1] + dy, 0.0])), K)
        try:
            text, _ = c.call("pick", {"x": int(round(u)), "y": int(round(v)), "hand": "auto", "object": name,
                                      "grasp": grasp})
            print("   ", text)
            c.call("place", {"x": int(round(tu)), "y": int(round(tv)), "hand": "auto"})
            time.sleep(1.0)
            q = truth(svc)[name]
            inside = abs(q[0] - TRAY_XY[0]) < TRAY_HALF[0] and abs(q[1] - TRAY_XY[1]) < TRAY_HALF[1]
            results.append((name, inside, f"final {np.round(q, 3).tolist()}"))
        except ToolError as e:
            results.append((name, False, f"{e.code}: {e.message}"))
            c.call("home")
    return results


def expect(call, code):
    try:
        call()
    except ToolError as e:
        return e.code == code, f"{e.code}: {e.message}"
    return False, "no hubo error"


def checks(port, backend, scene, kin):
    """Operator switch, stop and bad arguments, on a slow service (so the stop lands mid-motion)."""
    out = []
    svc = Service(port, backend, scene, 0, 0.3, extra=["--realtime"] if backend == "sim" else [])
    try:
        c = svc.client
        ok, info = expect(lambda: c.call("pick", {"x": 9999, "y": 10, "hand": "auto", "object": "x"}), "bad_request")
        out.append(("argumentos inválidos", ok, info))

        K = np.array(json.loads(c.call("camera_info")[0])["K"])
        name, p = next(iter(truth(svc).items()))
        u, v = project(kin.pelvis_to_cam(p), K)
        args = {"x": int(round(u)), "y": int(round(v)), "hand": "auto", "object": name, "grasp": "arriba"}
        stopper = threading.Timer(4.0, c.stop)
        stopper.start()
        ok, info = expect(lambda: c.call("pick", args), "stopped")
        stopper.cancel()
        _, imgs0 = c.call("look")
        time.sleep(1.5)
        _, imgs1 = c.call("look")
        still = float(np.abs(imgs0[0].astype(int) - imgs1[0].astype(int)).mean())
        out.append(("stop a medio pick", ok and still < 2.0, f"{info} (cambio de imagen después: {still:.2f})"))

        svc.disarm()
        ok, info = expect(lambda: c.call("home"), "disarmed")
        out.append(("interruptor desarmado", ok, info))
    finally:
        svc.close()
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seeds", type=int, default=2)
    ap.add_argument("--scenes", help="lista separada por comas (default: todas)")
    ap.add_argument("--grasp", default="arriba", choices=["arriba", "lado"])
    ap.add_argument("--backend", default="sim", choices=["sim", "fake"])
    ap.add_argument("--port", type=int, default=55630)
    a = ap.parse_args()
    kin = G1Kinematics()
    scenes = a.scenes.split(",") if a.scenes else [s for s in SCENES if SCENES[s]]
    seeds = range(a.seeds) if a.backend == "sim" else [None]   # fake_g1 has no seed option
    total = ok = 0
    for scene in scenes:
        for seed in seeds:
            svc = Service(a.port, a.backend, scene, seed, 0.5 if a.backend == "sim" else 0.4)
            try:
                results = pick_and_place(svc, kin, a.grasp)
            finally:
                svc.close()
            for name, inside, info in results:
                total += 1
                ok += inside
                print(f"{scene} seed {seed} {name:16s} {'OK ' if inside else 'FAIL'} {info}", flush=True)
    for name, passed, info in checks(a.port, a.backend, scenes[0], kin):
        total += 1
        ok += passed
        print(f"chequeo {name:24s} {'OK ' if passed else 'FAIL'} {info}", flush=True)
    print(f"\n{ok}/{total} OK por el servicio del robot [{a.backend}]")
    sys.exit(0 if ok == total else 1)


if __name__ == "__main__":
    main()
