"""How much error does the pick tolerate? selftest_sim with the errors of the real robot, no API.

The plain sim sees a perfect world. These options add, one at a time or together:
  --depth-shift PX              depth image shifted PX pixels right of the colour image (bad depth->colour
                                registration; the bug fixed on 2026-11-12 was ~31 px, ~4 cm at the table)
  --tcp-error DX,DY,DZ          the real Revo2 tool point sits this far (m, in the TCP frame) from the model's
  --cam-error RX,RY,RZ,TX,TY,TZ head camera rotated (deg) and moved (m) from the URDF mount, torso axes
The planner keeps the nominal values, like on the robot before calibration. The oracle clicks where each
object shows up in the colour image (segmentation centroid), like Fable does, so a camera error moves the
click with the image.

Each object ends as:
  OK    inside the tray
  FAIL  a check caught the problem (MotionError, or the lift check opened the hand)
  MISS  no check caught it and the object is not in the tray: the robot thought it worked

    MUJOCO_GL=egl python selftest_errors.py --depth-shift 31 --seeds 2
    MUJOCO_GL=egl python selftest_errors.py --tcp-error=-0.01,0,0      # negative values need the "="
"""
import argparse
import numpy as np
import mujoco
import pinocchio as pin

from kinematics import G1Kinematics, project
from robot_sim import SimRobot, SCENES, TRAY_XY, TRAY_HALF
from motion import Motion, MotionError

SPOTS = [(-0.025, -0.045), (0.022, 0.03)]     # a free spot in the tray per object, as in selftest_sim


def floats(text, n):
    v = [float(x) for x in text.split(",")]
    if len(v) != n:
        raise argparse.ArgumentTypeError(f"se esperaban {n} números separados por comas")
    return v


def click(robot, body):
    """Median pixel of a body in the head camera image, or None if it is not visible."""
    m, r = robot.model, robot.renderer
    mujoco.mj_forward(m, robot.data)
    r.enable_segmentation_rendering()
    r.update_scene(robot.data, camera="head")
    seg = r.render()
    r.disable_segmentation_rendering()
    geoms = np.flatnonzero(m.geom_bodyid == m.body(body).id)
    mask = (seg[:, :, 1] == mujoco.mjtObj.mjOBJ_GEOM) & np.isin(seg[:, :, 0], geoms)
    if not mask.any():
        return None
    v, u = np.nonzero(mask)
    return int(np.median(u)), int(np.median(v))


def inject(robot, depth_shift=0, tcp_error=None):
    """Errors the planner does not know about (the camera error goes in SimRobot's constructor)."""
    if tcp_error is not None:
        # Where the hand really grasps and carries from: the model's TCP plus the error, in the TCP frame.
        nominal, off = robot._tcp_world, pin.SE3(np.eye(3), np.asarray(tcp_error, float))
        robot._tcp_world = lambda side: nominal(side) * off
    if depth_shift:
        rgbd, k = robot.rgbd, int(depth_shift)

        def shifted():
            rgb, depth, K = rgbd()
            out = np.zeros_like(depth)            # pixels with no depth, like the RealSense
            if k > 0:
                out[:, k:] = depth[:, :-k]
            else:
                out[:, :k] = depth[:, -k:]
            return rgb, out, K
        robot.rgbd = shifted


def run(seed, scene, depth_shift=0, tcp_error=None, cam_error=None, grasp="arriba"):
    kin = G1Kinematics()
    robot = SimRobot(kin, seed=seed, scene=scene, cam_error=cam_error)
    inject(robot, depth_shift, tcp_error)
    motion = Motion(robot, kin, max_qd=0.5, log=lambda s: None)
    motion.home()
    tray_px = click(robot, "tray")
    tray_nominal = project(kin.pelvis_to_cam(np.array([TRAY_XY[0], TRAY_XY[1], 0.0])), robot.K)
    results = []
    for (name, _), (dx, dy) in zip(robot.object_positions().items(), SPOTS):
        px = click(robot, name)
        if px is None or tray_px is None:
            results.append((name, "FAIL", "no se ve en la imagen"))
            continue
        # Spot = the tray as seen in the image, plus the spot's nominal pixel offset from the tray centre.
        spot = project(kin.pelvis_to_cam(np.array([TRAY_XY[0] + dx, TRAY_XY[1] + dy, 0.0])), robot.K)
        tu, tv = np.round(np.array(tray_px) + spot - tray_nominal).astype(int)
        try:
            motion.pick(px[0], px[1], "auto", name, grasp)
            motion.place(int(tu), int(tv), "auto")
            robot.sleep(1.0)
            q = robot.object_positions()[name]
            inside = abs(q[0] - TRAY_XY[0]) < TRAY_HALF[0] and abs(q[1] - TRAY_XY[1]) < TRAY_HALF[1]
            results.append((name, "OK" if inside else "MISS", f"final {np.round(q, 3).tolist()}"))
        except MotionError as e:
            results.append((name, "FAIL", str(e)[:100]))
            motion.home()
    robot.close()
    return results


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--depth-shift", type=int, default=0, help="píxeles; ~31 px = 4 cm en la mesa")
    ap.add_argument("--tcp-error", type=lambda s: floats(s, 3), help="dx,dy,dz en m, marco del TCP")
    ap.add_argument("--cam-error", type=lambda s: floats(s, 6), help="rx,ry,rz en grados, tx,ty,tz en m")
    ap.add_argument("--seeds", type=int, default=2)
    ap.add_argument("--scenes", help="lista separada por comas (default: todas)")
    ap.add_argument("--grasp", default="arriba", choices=["arriba", "lado"])
    ap.add_argument("--quiet", action="store_true", help="solo la línea de resumen")
    a = ap.parse_args()
    cam = None if a.cam_error is None else (a.cam_error[:3], a.cam_error[3:])
    count = {"OK": 0, "FAIL": 0, "MISS": 0}
    for scene in (a.scenes.split(",") if a.scenes else [s for s in SCENES if SCENES[s]]):
        for seed in range(a.seeds):
            for name, status, info in run(seed, scene, a.depth_shift, a.tcp_error, cam, a.grasp):
                count[status] += 1
                if not a.quiet:
                    print(f"{scene} seed {seed} {name:16s} {status:4s} {info}", flush=True)
    total = sum(count.values())
    print(f"depth_shift={a.depth_shift} tcp_error={a.tcp_error} cam_error={a.cam_error} grasp={a.grasp}: "
          f"OK {count['OK']}/{total}, FAIL {count['FAIL']}, MISS {count['MISS']}", flush=True)


if __name__ == "__main__":
    main()
