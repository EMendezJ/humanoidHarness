"""Pick-and-place through the real-robot code path, without the robot and without the API.

Starts fake_g1.py, then drives robot_real.RealRobot over DDS (domain 1, lo) with the same oracle as
selftest_sim.py: it points at each object and at a free spot of the tray, then checks where the object
ended up. Exit code 0 only if every object is inside the tray.

    MUJOCO_GL=egl python selftest_dds.py [--scene lata_caja] [--grasp arriba]
"""
import argparse
import json
import os
import signal
import subprocess
import sys
import time
import numpy as np
import zmq

os.environ["HH_DOMAIN"] = "1"          # fake_g1's domain: this test must never reach a real robot

from kinematics import G1Kinematics, project
from robot_real import RealRobot
from robot_sim import SCENES, TRAY_XY, TRAY_HALF
from motion import Motion, MotionError

HERE = os.path.dirname(os.path.abspath(__file__))


def objects(port, timeout_ms=3000):
    """Ground truth from fake_g1 (sim only): {name: xyz relative to the pelvis}."""
    s = zmq.Context.instance().socket(zmq.REQ)
    s.setsockopt(zmq.RCVTIMEO, timeout_ms)
    s.setsockopt(zmq.LINGER, 0)
    s.connect(f"tcp://127.0.0.1:{port}")
    try:
        s.send(b"objects")
        return {k: np.array(v) for k, v in json.loads(s.recv()).items()}
    finally:
        s.close()


def run(a):
    t0 = time.time()
    while True:                        # the fake compiles the scene first: wait until it answers
        try:
            truth = objects(a.cam_port, 1000)
            break
        except zmq.Again:
            if time.time() - t0 > 60:
                raise RuntimeError("fake_g1.py no respondió en 60 s")
    robot = RealRobot("lo", "127.0.0.1", a.cam_port, hands=True)
    kin = G1Kinematics()
    motion = Motion(robot, kin, max_qd=a.speed)
    motion.home()
    _, _, K = robot.rgbd()
    spots = [(-0.025, -0.045), (0.022, 0.03)]       # a free spot in the tray per object, as in selftest_sim
    results = []
    for (name, p), (dx, dy) in zip(truth.items(), spots):
        u, v = project(kin.pelvis_to_cam(p), K)
        tu, tv = project(kin.pelvis_to_cam(np.array([TRAY_XY[0] + dx, TRAY_XY[1] + dy, 0.0])), K)
        try:
            msg, _, _ = motion.pick(int(round(u)), int(round(v)), "auto", name, a.grasp)
            print("   ", msg)
            motion.place(int(round(tu)), int(round(tv)), "auto")
            time.sleep(1.0)
            q = objects(a.cam_port)[name]
            inside = abs(q[0] - TRAY_XY[0]) < TRAY_HALF[0] and abs(q[1] - TRAY_XY[1]) < TRAY_HALF[1]
            results.append((name, inside, f"final {np.round(q, 3).tolist()}"))
        except MotionError as e:
            results.append((name, False, f"MotionError: {e}"))
            motion.home()
    robot.close()
    return results


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--scene", default="lata_caja", choices=[s for s in SCENES if SCENES[s]])
    ap.add_argument("--grasp", default="arriba", choices=["arriba", "lado"])
    ap.add_argument("--speed", type=float, default=0.4, help="rad/s articular; 0.4 es el default del agente en el robot real")
    ap.add_argument("--cam-port", type=int, default=55601, help="distinto del 55600 de un fake_g1 manual")
    a = ap.parse_args()
    fake = subprocess.Popen([sys.executable, os.path.join(HERE, "fake_g1.py"), "--scene", a.scene,
                             "--cam-port", str(a.cam_port)], cwd=HERE)
    try:
        results = run(a)
    finally:
        fake.send_signal(signal.SIGINT)
        try:
            fake.wait(10)
        except subprocess.TimeoutExpired:
            fake.kill()
    for name, inside, info in results:
        print(f"{a.scene} {name:16s} {'OK ' if inside else 'FAIL'} {info}")
    ok = sum(r[1] for r in results)
    print(f"\n{ok}/{len(results)} OK por DDS (RealRobot contra fake_g1)")
    sys.exit(0 if results and ok == len(results) else 1)


if __name__ == "__main__":
    main()
