"""Robot service test, without the API: the selftest_sim.py oracle, but every call goes through
robot_service.py in its own process, plus the service's own checks.

  1. Pick and place: the oracle points at each object and a free spot of the tray (same scenes and
     seeds as selftest_sim.py) and checks that every object ends up in the tray.
  2. Operator switch: with <operator-dir>/armed missing, a motion is refused with code "disarmed".
  3. Stop: a "stop" on the control port in the middle of a pick, and in the middle of an arm motion,
     returns "stopped", and the arms stay still short of the target.
  4. Bad arguments: a pixel outside the image returns "bad_request" and moves nothing.
  5. Low-level tools: joint_state, depth, a move_tcp into an object refused by the collision check, a
     move_tcp outside the box refused as bad_request, and a pick made only of move_tcp and set_hand.
  6. The service dies in the middle of a call: the client raises "unavailable" instead of waiting forever.

    MUJOCO_GL=egl python selftest_service.py [--seeds 2] [--scenes lata_caja] [--backend sim|fake]
"""
import argparse
import sys
import threading
import time

import numpy as np

from kinematics import G1Kinematics, project
from robot_service import ToolError
from robot_sim import SCENES, TRAY_XY, TRAY_HALF
from service_client import LocalService as Service

SPOTS = [(-0.025, -0.045), (0.022, 0.03)]     # a free spot in the tray per object, as in selftest_sim


def truth(svc, cam_port=55600):
    if svc.client.backend == "sim":
        return {k: np.array(v) for k, v in svc.client.call("sim_objects").data.items()}
    from selftest_dds import objects
    return objects(cam_port)


def pick_and_place(svc, kin, grasp):
    c = svc.client
    K = np.array(c.call("camera_info").data["K"])
    results = []
    for (name, p), (dx, dy) in zip(truth(svc).items(), SPOTS):
        u, v = project(kin.pelvis_to_cam(p), K)
        tu, tv = project(kin.pelvis_to_cam(np.array([TRAY_XY[0] + dx, TRAY_XY[1] + dy, 0.0])), K)
        try:
            r = c.call("pick", {"x": int(round(u)), "y": int(round(v)), "hand": "auto", "object": name,
                                "grasp": grasp})
            print("   ", r.text)
            c.call("place", {"x": int(round(tu)), "y": int(round(tv)), "hand": "auto"})
            time.sleep(1.0)
            q = truth(svc)[name]
            inside = abs(q[0] - TRAY_XY[0]) < TRAY_HALF[0] and abs(q[1] - TRAY_XY[1]) < TRAY_HALF[1]
            results.append((name, inside, f"final {np.round(q, 3).tolist()}"))
        except ToolError as e:
            results.append((name, False, f"{e.code}: {e.message}"))
            c.call("home")
    return results


def expect(call, code, reason=None):
    """(the call failed with this code, and this reason if given; what it returned)."""
    try:
        call()
    except ToolError as e:
        return e.code == code and (reason is None or e.reason == reason), f"{e.code} {e.reason}: {e.message}"
    return False, "no hubo error"


def checks(port, backend, scene, kin):
    """Operator switch, stop and bad arguments, on a slow service (so the stop lands mid-motion)."""
    out = []
    svc = Service(port, backend, scene, 0, 0.3, extra=["--realtime"] if backend == "sim" else [])
    try:
        c = svc.client
        ok, info = expect(lambda: c.call("pick", {"x": 9999, "y": 10, "hand": "auto", "object": "x"}), "bad_request")
        out.append(("argumentos inválidos", ok, info))

        K = np.array(c.call("camera_info").data["K"])
        name, p = next(iter(truth(svc).items()))
        u, v = project(kin.pelvis_to_cam(p), K)
        args = {"x": int(round(u)), "y": int(round(v)), "hand": "auto", "object": name, "grasp": "arriba"}
        stopper = threading.Timer(4.0, c.stop)
        stopper.start()
        ok, info = expect(lambda: c.call("pick", args), "stopped")
        stopper.cancel()
        imgs0 = c.call("look").images
        time.sleep(1.5)
        imgs1 = c.call("look").images
        still = float(np.abs(imgs0[0].astype(int) - imgs1[0].astype(int)).mean())
        out.append(("stop a medio pick", ok and still < 2.0, f"{info} (cambio de imagen después: {still:.2f})"))

        # A stop in the middle of an arm motion (not during planning): the arm stays short of the target.
        c.call("home")
        target = {"x": 0.30, "y": 0.30, "z": 0.20, "hand": "left"}
        stopper = threading.Timer(1.3, c.stop)
        stopper.start()
        ok, info = expect(lambda: c.call("move_tcp", target), "stopped")
        stopper.cancel()
        tcp = np.array(c.call("joint_state").data["left"]["tcp_m"])
        short = np.linalg.norm(tcp - [0.30, 0.30, 0.20])
        out.append(("stop a medio move_tcp", ok and short > 0.03, f"{info} (quedó a {short*100:.1f} cm del objetivo)"))

        svc.disarm()
        ok, info = expect(lambda: c.call("home"), "disarmed")
        out.append(("interruptor desarmado", ok, info))
    finally:
        svc.close()
    return out


def skill_checks(port, scene):
    """run_skill with the verified skill code/pick_can: it lifts the can; a stop or a failed skill comes back
    as the right error. Sim only, and not logged in runs.jsonl."""
    out = []
    svc = Service(port, "sim", scene, 0, 0.3, extra=["--no-skill-log"])
    try:
        c = svc.client
        if "run_skill" not in {t["name"] for t in c.tools()}:
            return [("run_skill", False, "no aparece: code/pick_can no está verificada")]
        z0 = truth(svc)["lata_verde"][2]
        r = c.call("run_skill", {"name": "pick_can"})
        z1 = truth(svc)["lata_verde"][2]
        out.append(("run_skill pick_can", z1 > z0 + 0.05 and bool(r.data["hands"]["right"]["held"]),
                    f"la lata subió {(z1 - z0) * 100:.0f} cm; {r.data['calls']} llamadas en {r.data['seconds']} s"))
        # The held can is no longer on the table, so find_objects does not see it: the skill fails cleanly.
        ok, info = expect(lambda: c.call("run_skill", {"name": "pick_can"}), "refused", "skill_failed")
        out.append(("run_skill con la lata ya en la mano", ok, info))
        ok, info = expect(lambda: c.call("run_skill", {"name": "no_existe"}), "bad_request")
        out.append(("run_skill desconocida", ok, info))
    finally:
        svc.close()
    svc = Service(port, "sim", scene, 0, 0.3, extra=["--no-skill-log", "--realtime"])
    try:
        c = svc.client
        ok, info = expect(lambda: c.call("run_skill", {"name": "pick_can", "args": '{"color": "morado"}'}),
                          "refused", "skill_failed")
        out.append(("run_skill que falla", ok, info))
        stopper = threading.Timer(4.0, c.stop)
        stopper.start()
        ok, info = expect(lambda: c.call("run_skill", {"name": "pick_can"}), "stopped")
        stopper.cancel()
        out.append(("stop a media skill", ok, info))
    finally:
        svc.close()
    return out


def crash_check(port, backend, scene):
    """The service dies in the middle of a call: the client raises "unavailable" within about 15 s and does not
    hang (the control-port heartbeat in service_client.py)."""
    import signal
    svc = Service(port, backend, scene, 0, 0.5)
    out = {}

    def call():
        try:
            svc.client.call("ask_operator", {"message": "espera por favor", "timeout_s": 120})
            out["r"] = "respondió"
        except ToolError as e:
            out["r"] = e.code
    try:
        t0 = time.time()
        th = threading.Thread(target=call, daemon=True)
        th.start()
        time.sleep(2)
        svc.proc.send_signal(signal.SIGKILL)
        th.join(30)
        secs = time.time() - t0 - 2
        return [("servicio cae a media llamada", not th.is_alive() and out.get("r") == "unavailable",
                 f"{'sigue esperando' if th.is_alive() else out['r']} a los {secs:.0f} s")]
    finally:
        svc.close()


def lowlevel(port, backend, scene, kin):
    """The low-level tools: reads, refusals, and a pick built from move_tcp and set_hand."""
    out = []
    svc = Service(port, backend, scene, 0, 0.5 if backend == "sim" else 0.4)
    try:
        c = svc.client
        js = c.call("joint_state").data
        ok = all(len(js[s]["q_rad"]) == 7 and len(js[s]["tcp_m"]) == 3 and len(js[s]["hand"]) == 6
                 for s in ("left", "right"))
        out.append(("joint_state", ok, f"tcp izq {js['left']['tcp_m']}, der {js['right']['tcp_m']}"))
        r = c.call("depth")
        out.append(("depth", len(r.images) == 1 and r.images[0].shape[:2] == (480, 640) and r.data["far_m"] > r.data["near_m"],
                    r.text[:60]))
        ok, info = expect(lambda: c.call("move_tcp", {"x": 0.3, "y": 0.0, "z": 0.9}), "bad_request")
        out.append(("move_tcp fuera de la caja", ok, info))

        K = np.array(c.call("camera_info").data["K"])
        name, p = next(iter(truth(svc).items()))
        u, v = project(kin.pelvis_to_cam(p), K)
        seen = c.call("inspect_point", {"x": int(round(u)), "y": int(round(v))}).data
        support, height = seen["support_z"], seen["object_height_m"]
        hand = "right" if p[1] < 0 else "left"
        gz = max(support + height - 0.035, support + 0.025)
        ok, info = expect(lambda: c.call("move_tcp", {"x": float(p[0]), "y": float(p[1]), "z": gz, "hand": hand}),
                          "refused", "hand_clearance")
        out.append(("move_tcp contra el objeto", ok, info))

        z0 = truth(svc)[name][2]
        steps = []
        try:
            for pitch, yaw in ((0, 0), (15, 0), (0, 20), (15, 20), (30, 0), (0, 40)):
                pose = {"x": float(p[0]), "y": float(p[1]), "hand": hand, "pitch": pitch, "yaw": yaw}
                try:
                    c.call("set_hand", {"hand": hand, "position": "open"})
                    c.call("move_tcp", {**pose, "z": gz + 0.12})
                    c.call("move_tcp", {**pose, "z": gz, "mode": "line", "clear_radius": 0.06})
                    break
                except ToolError as e:
                    steps.append(f"pitch {pitch} yaw {yaw}: {e.message[:70]}")
                    c.call("home")
            else:
                raise ToolError("refused", "; ".join(steps))
            r = c.call("set_hand", {"hand": hand, "position": "closed", "object": name})
            print("   ", r.text)
            c.call("move_tcp", {**pose, "z": gz + 0.12, "mode": "line"})
            time.sleep(0.5)
            lift = truth(svc)[name][2] - z0
            held = c.call("status").data["hands"][hand]["held"] == name
            out.append(("pick con move_tcp y set_hand", lift > 0.08 and held,
                        f"subió {lift*100:.1f} cm, status lo marca: {held}"))
            c.call("set_hand", {"hand": hand, "position": "open"})
            out.append(("set_hand open suelta", c.call("status").data["hands"][hand]["held"] is None, ""))
        except ToolError as e:
            out.append(("pick con move_tcp y set_hand", False, f"{e.code}: {e.message}"))
        svc.disarm()
        ok, info = expect(lambda: c.call("set_hand", {"hand": hand, "position": "closed"}), "disarmed")
        out.append(("set_hand desarmado", ok, info))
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
    ap.add_argument("--only-lowlevel", action="store_true", help="solo las herramientas de bajo nivel")
    ap.add_argument("--only-skills", action="store_true", help="solo run_skill (sim)")
    a = ap.parse_args()
    kin = G1Kinematics()
    scenes = a.scenes.split(",") if a.scenes else [s for s in SCENES if SCENES[s]]
    seeds = range(a.seeds) if a.backend == "sim" else [None]   # fake_g1 has no seed option
    total = ok = 0
    if a.only_lowlevel or a.only_skills:
        scenes, seeds = scenes[:1], []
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
    extra_checks = []
    if not a.only_skills:
        extra_checks += [] if a.only_lowlevel else checks(a.port, a.backend, scenes[0], kin)
        extra_checks += lowlevel(a.port, a.backend, scenes[0], kin)
        extra_checks += crash_check(a.port, a.backend, scenes[0])
    if a.backend == "sim" and not a.only_lowlevel:
        extra_checks += skill_checks(a.port, "lata_vaso")
    for name, passed, info in extra_checks:
        total += 1
        ok += passed
        print(f"chequeo {name:24s} {'OK ' if passed else 'FAIL'} {info}", flush=True)
    print(f"\n{ok}/{total} OK por el servicio del robot [{a.backend}]")
    sys.exit(0 if ok == total else 1)


if __name__ == "__main__":
    main()
