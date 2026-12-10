"""Drawer test, without the API: the service tools can open the drawer of the `cajon` scene, put both cups in
it and close it, with fixed logic (no agent) and the handle found by find_objects. This is the hand-written
reference for the open_drawer and close_drawer skills; the ground truth (sim_objects) is used only to check.

Each seed passes when the drawer opened at least 17 cm, both cups ended inside it, and it closed to under 2 cm.

--tools does the same with grasp_handle, pull_until and push_until only (no offsets, no wrist angles), and
also closes the drawer from the cajon_abierto scene. It is the test for those tools (docs/adr/0009).

    MUJOCO_GL=egl python selftest_drawer.py [--seeds 3] [--depth-shift 8] [--port 55670] [--snapshots runs/cajon]
    MUJOCO_GL=egl python selftest_drawer.py --tools [--seed-start 100]
    python selftest_drawer.py --seeds 1 --viewer          # watch it in the MuJoCo window (needs a display)
"""
import argparse
import os
import sys

import cv2

import numpy as np

from robot_service import ToolError
from robot_sim import FURN_HALF_Y, FURN_BACK
from service_client import LocalService

YAW = 50                 # wrist turned toward the midline: the hand reaches the handle and pulls 20 cm
TRAVEL = 0.20            # drawer travel (robot_sim.DRAWER_TRAVEL)
DROP = (0.085, 0.06)     # cup drop spot: this far behind the open drawer's front, and to each side of its middle


def drawer(c):
    """The find_objects entry with a handle (the drawer), or None."""
    return next((o for o in c.call("find_objects").data["objects"] if o["handle"]), None)


def move_handle(c, side, dx, dy=0.0):
    """Hook the handle, move it dx along x (as far as the arm reaches, up to 2 cm short), let go, lift."""
    h = np.array(drawer(c)["handle"]["position"]) + [0, dy, 0]

    def tcp(p, mode="line"):
        c.call("move_tcp", {"hand": side, "x": p[0], "y": p[1], "z": p[2], "yaw": YAW, "mode": mode,
                            "clear_radius": 0.08})

    c.call("set_hand", {"hand": side, "position": "hook"})
    tcp(h + [0, 0, 0.07], "free")
    tcp(h)
    c.call("set_hand", {"hand": side, "position": "closed", "object": "jaladera", "fixed": True})
    for d in (dx, dx - np.sign(dx) * 0.01, dx - np.sign(dx) * 0.02):
        try:
            tcp(h + [d, 0, 0])
            break
        except ToolError as e:
            if e.reason != "unreachable":
                raise
    c.call("set_hand", {"hand": side, "position": "open"})
    tcp(h + [d, 0, 0.07])
    c.call("home")


def with_tools(c, push, distance):
    """grasp_handle, then pull_until or push_until, then let go and go home. Returns the distance moved."""
    side = c.call("grasp_handle", {"hand": "auto"}).data["hand"]
    moved = c.call("push_until" if push else "pull_until", {"distance": distance}).data["moved_m"]
    c.call("set_hand", {"hand": side, "position": "open"})
    c.call("home")
    return moved


def run_close(port, seed, depth_shift):
    """cajon_abierto: close the open drawer with the tools only."""
    svc = LocalService(port, "sim", "cajon_abierto", seed, 0.5, extra=["--no-skill-log", "--depth-shift", str(depth_shift)])
    c = svc.client
    try:
        with_tools(c, True, TRAVEL + 0.01)
        closed = c.call("sim_objects").data["cajon_abierto_m"][0]
        return [(f"semilla {seed} cerrar abierto", closed < 0.02, f"quedó abierto {closed * 100:.1f} cm")]
    except ToolError as e:
        return [(f"semilla {seed} cerrar abierto", False, f"{e.code} {e.reason}: {e.message}")]
    finally:
        svc.close()


def run(port, seed, depth_shift, viewer=False, snapshots=None, tools=False):
    extra = ["--no-skill-log", "--depth-shift", str(depth_shift)] + (["--viewer"] if viewer else [])
    svc = LocalService(port, "sim", "cajon", seed, 0.5, extra=extra)
    c = svc.client
    out = []

    def snap(stage):
        if snapshots:
            os.makedirs(snapshots, exist_ok=True)
            cv2.imwrite(os.path.join(snapshots, f"semilla{seed}_{stage}.jpg"), c.call("look").images[0][:, :, ::-1])

    try:
        snap("1_cerrado")
        if tools:
            with_tools(c, False, TRAVEL)
        else:
            move_handle(c, "right", -TRAVEL)
        snap("2_abierto")
        opened = c.call("sim_objects").data["cajon_abierto_m"][0]
        out.append((f"semilla {seed} abrir", opened > 0.17, f"abrió {opened * 100:.1f} cm"))
        d = drawer(c)
        if d is None:
            raise ToolError("refused", "find_objects no ve la jaladera con el cajón abierto", reason="no_depth")
        face, mid = d["handle"]["face_x"], d["handle"]["position"][1]
        for o in [o for o in c.call("find_objects").data["objects"] if o["color"] in ("rojo", "azul")]:
            side = "left" if o["position"][1] > 0 else "right"
            c.call("pick", {"x": o["pixel"][0], "y": o["pixel"][1], "hand": side, "object": f"vaso {o['color']}"})
            c.call("place_at", {"x": face + DROP[0], "y": mid + (DROP[1] if side == "left" else -DROP[1]), "hand": side})
        snap("3_vasos_dentro")
        if tools:
            with_tools(c, True, TRAVEL + 0.01)
        else:
            move_handle(c, "right", +TRAVEL, -0.04)
        snap("4_cerrado")
        t = c.call("sim_objects").data
        closed = t["cajon_abierto_m"][0]
        front, mid_y = t["jaladera"][0] + 0.033, t["jaladera"][1]      # the unit moves with the seed
        inside = all(front < t[n][0] < front + FURN_BACK - 0.43 and abs(t[n][1] - mid_y) < FURN_HALF_Y
                     and t[n][2] > 0.06 for n in ("vaso_rojo", "vaso_azul"))
        out.append((f"semilla {seed} vasos dentro", inside,
                    ", ".join(f"{n} {np.round(t[n], 3).tolist()}" for n in ("vaso_rojo", "vaso_azul"))))
        out.append((f"semilla {seed} cerrar", closed < 0.02, f"quedó abierto {closed * 100:.1f} cm"))
    except ToolError as e:
        out.append((f"semilla {seed}", False, f"{e.code} {e.reason}: {e.message}"))
    finally:
        svc.close()
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seeds", type=int, default=3)
    ap.add_argument("--depth-shift", type=int, default=8)
    ap.add_argument("--port", type=int, default=55670)
    ap.add_argument("--viewer", action="store_true", help="ventana de MuJoCo (necesita pantalla)")
    ap.add_argument("--snapshots", help="carpeta para una foto de la cámara en cada etapa")
    ap.add_argument("--tools", action="store_true", help="solo grasp_handle, pull_until y push_until")
    ap.add_argument("--seed-start", type=int, default=0)
    a = ap.parse_args()
    seeds = range(a.seed_start, a.seed_start + a.seeds)
    results = [r for seed in seeds for r in run(a.port, seed, a.depth_shift, a.viewer, a.snapshots, a.tools)]
    if a.tools:
        results += [r for seed in seeds for r in run_close(a.port, seed, a.depth_shift)]
    ok = 0
    for name, passed, info in results:
        ok += passed
        print(f"{name:26s} {'OK ' if passed else 'FAIL'} {info}", flush=True)
    print(f"\n{ok}/{len(results)} OK cajón (depth_shift {a.depth_shift})")
    sys.exit(0 if ok == len(results) else 1)


if __name__ == "__main__":
    main()
