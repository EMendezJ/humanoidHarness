"""Robot service: the only process that commands the robot (sim, fake G1 or real G1).

An agent never touches the robot. It sends tool calls to this process, and this process checks each
call, asks the operator when required, runs it with skills.py and writes it to an audit log. The
limits live here, so no agent can change them:

  - arms that may move, joint speed (capped per backend) and the workspace box of skills.py,
  - the operator's arm switch: a motion runs only while <operator-dir>/armed exists, and removing the
    file in the middle of a motion freezes the arms (the agent's sandbox must not see that folder),
  - the operator's Enter before each motion (real robot, unless --auto),
  - Ctrl+C in this terminal or a "stop" on the control port freezes the arms where they are.

    # simulation
    MUJOCO_GL=egl python robot_service.py --backend sim --scene lata_vaso
    # fake G1 over DDS (start fake_g1.py first)
    python robot_service.py --backend fake
    # real G1 hanging in debug mode
    python robot_service.py --backend real --iface eth0 --cam-host 127.0.0.1 --arms left \\
        --operator-dir ~/hh_operator
    touch ~/hh_operator/armed           # the operator arms the robot; rm it to stop and disarm

Protocol (ZMQ, JSON). Tool port (REQ/REP): {"tool": name, "args": {...}, "client": "..."} ->
{"ok": true, "text": str, "images": [base64 JPEG]} or {"ok": false, "error": {"code", "message",
"retry"}}. Control port = tool port + 1 (REQ/REP, answered while a tool runs): {"op": "stop"} or
{"op": "info"}. service_client.py wraps both.
"""
import argparse
import base64
import datetime
import json
import os
import sys
import threading
import time
import traceback

import cv2
import numpy as np
import zmq

from kinematics import G1Kinematics
from skills import Skills, SkillError, OperatorRejected, Stopped, GRASPS, WORKSPACE
from hand_model import OPEN as HAND_OPEN, CLOSED as HAND_CLOSED

DEFAULT_PORT = 55620
SPEED_CAP = {"sim": 2.0, "fake": 1.0, "real": 1.0}   # rad/s; real = robot_real.MAX_TARGET_SPEED
SPEED_DEFAULT = {"sim": 1.0, "fake": 0.4, "real": 0.4}
MOTION_TOOLS = {"pick", "place", "home", "move_tcp", "set_hand"}
IMG_W, IMG_H = 640, 480
HAND_PRESETS = {"open": HAND_OPEN, "closed": HAND_CLOSED}


class ToolError(Exception):
    """Error shape every client sees. retry: the agent can try again with other arguments."""
    def __init__(self, code, message, retry=False):
        super().__init__(message)
        self.code, self.message, self.retry = code, message, retry

    def as_dict(self):
        return {"code": self.code, "message": self.message, "retry": self.retry}


# ==================================================================== argument checks
def _int(args, key, lo, hi):
    v = args.get(key)
    if not isinstance(v, int) or isinstance(v, bool) or not lo <= v <= hi:
        raise ToolError("bad_request", f"'{key}' debe ser un entero entre {lo} y {hi}")
    return v


def _choice(args, key, options, default=None):
    v = args.get(key, default)
    if v not in options:
        raise ToolError("bad_request", f"'{key}' debe ser uno de {list(options)}")
    return v


def _float(args, key, lo, hi, default=None):
    v = args.get(key, default)
    if not isinstance(v, (int, float)) or isinstance(v, bool) or not lo <= v <= hi:
        raise ToolError("bad_request", f"'{key}' debe ser un número entre {lo} y {hi}")
    return float(v)


def _hand_q6(args):
    v = args.get("position")
    if isinstance(v, str) and v in HAND_PRESETS:
        return HAND_PRESETS[v]
    if (isinstance(v, list) and len(v) == 6
            and all(isinstance(x, (int, float)) and not isinstance(x, bool) and 0 <= x <= 1 for x in v)):
        return np.array(v, float)
    raise ToolError("bad_request", f"'position' debe ser uno de {list(HAND_PRESETS)} o una lista de 6 números "
                                   "entre 0 (abierto) y 1 (cerrado)")


def _text(args, key, default, max_len=40):
    v = args.get(key, default)
    if not isinstance(v, str) or not 0 < len(v) <= max_len:
        raise ToolError("bad_request", f"'{key}' debe ser texto de 1 a {max_len} caracteres")
    return v


# ==================================================================== the tool host
class ToolHost:
    """Runs tool calls on Skills with the service's checks. Used in-process by agent.py too."""

    def __init__(self, skills, backend, operator_dir=None, audit_dir=None, log=print, unattended=False):
        """unattended (sim and fake only): no Enter at start-up and no lowering at the end."""
        if unattended and backend == "real":
            raise ValueError("unattended no se permite con el robot real")
        self.skills, self.robot, self.backend = skills, skills.robot, backend
        self.unattended = unattended
        self.arms = tuple(skills.arms)
        self.operator_dir = os.path.expanduser(operator_dir) if operator_dir else None
        self.audit_dir = audit_dir
        self.stop = skills.stop if skills.stop is not None else threading.Event()
        skills.stop = self.stop
        self.log = log
        self.busy = None
        self.n_img = 0
        if self.operator_dir:
            os.makedirs(self.operator_dir, exist_ok=True)
        if audit_dir:
            os.makedirs(audit_dir, exist_ok=True)

    # ------------------------------------------------------------ operator switch
    def armed(self):
        return self.operator_dir is None or os.path.exists(os.path.join(self.operator_dir, "armed"))

    def _watch_arm_switch(self, done):
        """While a motion runs: the armed file disappearing is a stop."""
        while not done.wait(0.1):
            if not self.armed():
                self.stop.set()
                return

    # ------------------------------------------------------------ tools
    def call(self, name, args=None, client=""):
        """Returns (text, images). Raises ToolError."""
        args = dict(args or {})
        t0 = time.time()
        try:
            text, images = self._dispatch(name, args)
            self._audit(client, name, args, t0, text=text, images=images)
            return text, images
        except ToolError as e:
            self._audit(client, name, args, t0, error=e)
            raise

    def _dispatch(self, name, args):
        sk = self.skills
        if name == "status":
            return sk.status(), []
        if name == "look":
            return sk.status(), [sk.look()]
        if name == "inspect_point":
            return self._run(sk.inspect_point, _int(args, "x", 0, IMG_W - 1), _int(args, "y", 0, IMG_H - 1))
        if name == "joint_state":
            return json.dumps(sk.joint_state()), []
        if name == "depth":
            return self._run(sk.depth_view)
        if name == "camera_info":
            _, _, K = self.robot.rgbd()
            return json.dumps({"K": np.asarray(K).tolist(), "width": IMG_W, "height": IMG_H}), []
        if name == "feed":            # sim recordings: text for the reasoning panel; moves nothing
            if hasattr(self.robot, "feed_add"):
                self.robot.feed_add(_text(args, "kind", "said", 16), str(args.get("text", ""))[:4000],
                                    bool(args.get("hold", True)))
            return "", []
        if name == "sim_objects":     # ground truth for tests, simulation only
            if not hasattr(self.robot, "object_positions"):
                raise ToolError("bad_request", "sim_objects solo existe en la simulación")
            return json.dumps({k: np.asarray(v).tolist() for k, v in self.robot.object_positions().items()}), []
        if name in MOTION_TOOLS:
            hand = ("auto",) + self.arms
            if name == "pick":
                call = (sk.pick, _int(args, "x", 0, IMG_W - 1), _int(args, "y", 0, IMG_H - 1),
                        _choice(args, "hand", hand, "auto"), _text(args, "object", "objeto"),
                        _choice(args, "grasp", GRASPS, "arriba"))
            elif name == "place":
                call = (sk.place, _int(args, "x", 0, IMG_W - 1), _int(args, "y", 0, IMG_H - 1),
                        _choice(args, "hand", hand, "auto"))
            elif name == "move_tcp":
                p = [_float(args, k, *WORKSPACE[k]) for k in "xyz"]
                call = (sk.move_tcp, self._side(args, hand), p, _choice(args, "grasp", GRASPS, "arriba"),
                        _float(args, "pitch", -10, 70, 0.0), _float(args, "yaw", -60, 60, 0.0),
                        _choice(args, "mode", ("free", "line"), "free"),
                        _float(args, "clear_radius", 0.0, 0.08, 0.0))
            elif name == "set_hand":
                q6 = _hand_q6(args)
                obj = _text(args, "object", "-") if "object" in args else None
                call = (sk.set_hand_to, self._side(args, hand), q6, obj)
            else:
                call = (sk.home,)
            text, images = self._motion(name, *call)
            if name != "home":
                text += " " + sk.status()
            return text, images
        raise ToolError("bad_request", f"herramienta desconocida '{name}'")

    def _side(self, args, options):
        """Low-level tools name one hand; auto is allowed only when one arm can move."""
        side = _choice(args, "hand", options, "auto")
        if side == "auto":
            if len(self.arms) > 1:
                raise ToolError("bad_request", "hay dos brazos libres: 'hand' debe ser left o right")
            side = self.arms[0]
        return side

    def _run(self, fn, *a):
        try:
            return fn(*a)
        except ToolError:
            raise
        except SkillError as e:
            raise ToolError("skill", str(e), retry=True)
        except Exception as e:
            traceback.print_exc()
            raise ToolError("internal", f"falla interna del robot: {e}")

    def _motion(self, name, fn, *a):
        if not self.armed():
            raise ToolError("disarmed", "el robot está desarmado: el operador debe armarlo antes de mover. "
                                        "Espera instrucciones.")
        self.stop.clear()
        done = threading.Event()
        if self.operator_dir:
            threading.Thread(target=self._watch_arm_switch, args=(done,), daemon=True).start()
        self.busy = name
        try:
            return fn(*a)
        except KeyboardInterrupt:       # Ctrl+C in the terminal that runs this host
            self.freeze()
            raise ToolError("stopped", "el operador detuvo el movimiento con Ctrl+C; los brazos quedaron quietos "
                                       "donde estaban. Espera nuevas instrucciones.")
        except Stopped as e:
            reason = "" if self.armed() else " (el operador desarmó el robot)"
            raise ToolError("stopped", f"{e}{reason}. Espera nuevas instrucciones.")
        except OperatorRejected as e:
            raise ToolError("rejected", str(e))
        except SkillError as e:
            raise ToolError("skill", str(e), retry=True)
        except Exception as e:
            traceback.print_exc()
            self.freeze()
            raise ToolError("internal", f"falla interna del robot: {e}")
        finally:
            done.set()
            self.busy = None

    def freeze(self):
        """Hold the arms at their measured pose."""
        q = self.robot.arm_q()
        self.robot.command_arm(q, self.skills.kin.gravity_tau(q))
        self.log("[detenido: brazos quietos en su posición actual]")

    # ------------------------------------------------------------ audit log
    def _audit(self, client, name, args, t0, text=None, images=(), error=None):
        if not self.audit_dir or name == "feed":
            return
        files = []
        for img in images or ():
            self.n_img += 1
            f = f"img_{self.n_img:04d}.jpg"
            cv2.imwrite(os.path.join(self.audit_dir, f), img[:, :, ::-1], [cv2.IMWRITE_JPEG_QUALITY, 88])
            files.append(f)
        rec = dict(t=t0, dt=round(time.time() - t0, 3), client=client, tool=name, args=args,
                   ok=error is None, text=text, images=files, error=error.as_dict() if error else None)
        with open(os.path.join(self.audit_dir, "audit.jsonl"), "a") as f:
            f.write(json.dumps(rec, ensure_ascii=False, default=str) + "\n")

    # ------------------------------------------------------------ real robot start and end
    def startup(self):
        """Real robot: raise the working arm(s) to the ready pose with the table away."""
        if self.backend == "sim":
            self.skills.home()          # start with the hands up and out of the camera's view
            return
        sk = self.skills
        print("Subiendo el brazo a la pose de espera (mesa lejos)...")
        for side in self.arms:
            try:
                sk._play(side, sk.route(side, sk.ready_q[side]))
            except SkillError as e:
                print(f"No subo el brazo {side}: {e}")
                raise SystemExit(1)
        if not self.unattended:
            input("Brazo arriba. Acomoda la mesa y el objeto y presiona Enter para empezar: ")

    def shutdown(self, q_start):
        """Real robot: once this process exits nothing commands the arms, so lower them first."""
        if self.backend != "sim" and not self.unattended:
            sk = self.skills
            try:
                if input("\nAleja la mesa y presiona Enter para bajar el brazo a como estaba al inicio "
                         "(q = dejarlo donde está): ").strip().lower() != "q":
                    self.stop.clear()
                    for side, sl in (("left", slice(0, 7)), ("right", slice(7, 14))):
                        if side in self.arms:
                            sk._play(side, sk.route(side, sk.ready_q[side]))
                            sk._play(side, sk.route(side, q_start[sl]))
            except (KeyboardInterrupt, EOFError):
                pass
            except SkillError as e:
                print(f"No bajo el brazo automáticamente: {e}")
        self.robot.close()


# ==================================================================== building a backend
def add_backend_args(ap):
    ap.add_argument("--backend", choices=["sim", "fake", "real"], default="sim",
                    help="sim: MuJoCo en este proceso. fake: fake_g1.py por DDS (dominio 1, lo). real: el G1")
    ap.add_argument("--iface", default=os.environ.get("HH_IFACE", "enx0c37969f434c"), help="interfaz cableada al robot (real)")
    ap.add_argument("--cam-host", default=os.environ.get("HH_CAM_HOST", "192.168.123.164"), help="IP de la Jetson con cam_server.py")
    ap.add_argument("--cam-port", type=int, default=55600)
    ap.add_argument("--no-hands", action="store_true", help="no mandar comandos a las BrainCo")
    ap.add_argument("--arms", choices=["left", "right", "both"], default="both",
                    help="brazos que se pueden mover; el otro queda bloqueado en su pose inicial")
    ap.add_argument("--table-z", type=float, help="altura de la mesa vs pelvis (m), si no hay depth")
    ap.add_argument("--speed", type=float, default=None, help="rad/s articular (sim 1.0, real 0.4)")
    ap.add_argument("--auto", action="store_true", help="no pedir confirmación antes de mover (real y fake)")
    ap.add_argument("--confirm", action="store_true", help="pedir confirmación también en sim")
    ap.add_argument("--view", action="store_true", help="ventana con la imagen de cada movimiento")
    ap.add_argument("--viewer", action="store_true", help="visor MuJoCo (sim)")
    ap.add_argument("--realtime", action="store_true", help="sim a velocidad real sin visor")
    ap.add_argument("--scene", default="lata_vaso", help="escena de la simulación: recoger_mesa | lata_vaso | lata_caja | cilindro_azul | vacia")
    ap.add_argument("--seed", type=int, default=None, help="semilla de la escena (sim)")
    ap.add_argument("--record", help="sim: graba la sesión en este .mp4")
    ap.add_argument("--seg-host", default=os.environ.get("HH_SEG_HOST"),
                    help="host del servidor SAM2 (segment.py serve); sin esto el pick usa solo la depth del clic")
    ap.add_argument("--seg-port", type=int, default=55610)
    ap.add_argument("--unattended", action="store_true",
                    help="sim y fake: sin Enter al arrancar ni al salir (pruebas automáticas)")
    ap.add_argument("--operator-dir", help="carpeta del interruptor del operador: solo se mueve si existe <dir>/armed")


def make_confirm(view):
    def confirm(text, img):
        print(f"\n\033[1;35m{text}\033[0m")
        if view:
            cv2.imshow("fable_pick", img[:, :, ::-1])
            cv2.waitKey(1)
        ans = input("¿Ejecutar? [Enter] = sí, n <motivo> = no: ").strip()
        if ans.lower().startswith("n"):
            return False, ans[1:].strip()
        return True, ""
    return confirm


def build_host(a, audit_dir=None):
    """Robot + Skills + ToolHost from the add_backend_args options. Returns (host, q_start)."""
    kin = G1Kinematics()
    arms = ("left", "right") if a.arms == "both" else (a.arms,)
    if a.backend == "sim":
        from robot_sim import SimRobot
        robot = SimRobot(kin, realtime=a.viewer or a.realtime, viewer=a.viewer, scene=a.scene, seed=a.seed)
        if a.record:
            robot.start_recording(a.record)
        ask = a.confirm
    else:
        if a.backend == "fake":
            os.environ["HH_DOMAIN"] = "1"          # fake_g1's domain: never the real robot
            iface, cam_host = "lo", "127.0.0.1"
        else:
            iface, cam_host = a.iface, a.cam_host
        from robot_real import RealRobot
        robot = RealRobot(iface, cam_host, a.cam_port, hands=not a.no_hands, arms=arms)
        ask = not a.auto
    speed = min(a.speed or SPEED_DEFAULT[a.backend], SPEED_CAP[a.backend])

    def log(s):
        print(f"\033[35m{s}\033[0m")
        robot.caption = s           # shown in sim recordings

    segmenter = None
    if a.seg_host:
        from segment import SegClient
        segmenter = SegClient(a.seg_host, a.seg_port)
        if segmenter.ping():
            print(f"SAM2: tcp://{a.seg_host}:{a.seg_port}")
        else:
            print(f"\033[33mSAM2 no responde en tcp://{a.seg_host}:{a.seg_port} (¿corriste start_seg.sh?); "
                  f"el pick usará solo la depth del clic\033[0m")
            segmenter = None
    skills = Skills(robot, kin, table_z=a.table_z, max_qd=speed, confirm=make_confirm(a.view) if ask else None,
                    log=log, arms=arms, segmenter=segmenter, stop=threading.Event())
    host = ToolHost(skills, a.backend, operator_dir=a.operator_dir, audit_dir=audit_dir, log=log,
                    unattended=a.unattended)
    return host, robot.arm_q()


def run_dir(kind, backend):
    d = os.path.join(os.path.dirname(os.path.abspath(__file__)), "runs",
                     datetime.datetime.now().strftime("%Y%m%d_%H%M%S") + f"_{kind}_{backend}")
    os.makedirs(d, exist_ok=True)
    return d


# ==================================================================== serving
def _encode(img):
    ok, buf = cv2.imencode(".jpg", np.ascontiguousarray(img[:, :, ::-1]), [cv2.IMWRITE_JPEG_QUALITY, 95])
    return base64.standard_b64encode(buf.tobytes()).decode()


def _control_loop(host, ctx, endpoint, info):
    sock = ctx.socket(zmq.REP)
    sock.bind(endpoint)
    while True:
        try:
            req = json.loads(sock.recv())
        except zmq.ContextTerminated:
            return
        except ValueError:
            sock.send_json({"ok": False, "error": {"code": "bad_request", "message": "JSON inválido", "retry": False}})
            continue
        op = req.get("op")
        if op == "stop":
            host.stop.set()
            host.log(f"[stop pedido por {req.get('client', '?')}]")
            sock.send_json({"ok": True, "busy": host.busy})
        elif op == "info":
            sock.send_json({"ok": True, **info, "busy": host.busy, "armed": host.armed()})
        else:
            sock.send_json({"ok": False, "error": {"code": "bad_request", "message": f"op desconocida {op}",
                                                   "retry": False}})


def serve(host, bind, port):
    ctx = zmq.Context.instance()
    info = {"backend": host.backend, "arms": list(host.arms), "speed": host.skills.max_qd,
            "operator_switch": host.operator_dir is not None}
    threading.Thread(target=_control_loop, args=(host, ctx, f"tcp://{bind}:{port + 1}", info), daemon=True).start()
    sock = ctx.socket(zmq.REP)
    sock.bind(f"tcp://{bind}:{port}")
    poller = zmq.Poller()
    poller.register(sock, zmq.POLLIN)
    print(f"Servicio del robot [{host.backend}] en tcp://{bind}:{port} (control {port + 1}). "
          f"Brazos: {', '.join(host.arms)}. Velocidad {host.skills.max_qd} rad/s. Ctrl+C sin movimiento = salir.")
    while True:
        if not poller.poll(200):
            continue
        raw = sock.recv()
        try:
            req = json.loads(raw)
            name, args, client = req["tool"], req.get("args") or {}, str(req.get("client", ""))[:40]
            if not isinstance(args, dict):
                raise ValueError
        except (ValueError, KeyError, TypeError):
            sock.send_json({"ok": False, "error": {"code": "bad_request", "message": "petición inválida", "retry": False}})
            continue
        if name not in ("feed",):
            print(f"\033[36m→ {client or '?'}: {name}({json.dumps(args, ensure_ascii=False)})\033[0m")
        try:
            text, images = host.call(name, args, client)
            reply = {"ok": True, "text": text, "images": [_encode(i) for i in images]}
        except ToolError as e:
            reply = {"ok": False, "error": e.as_dict()}
            print(f"\033[33m  {e.code}: {e.message}\033[0m")
        sock.send_json(reply)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    add_backend_args(ap)
    ap.add_argument("--bind", default="127.0.0.1", help="dirección de escucha; 127.0.0.1 = solo esta máquina")
    ap.add_argument("--port", type=int, default=DEFAULT_PORT, help="puerto de herramientas; control = puerto + 1")
    a = ap.parse_args()
    if a.backend == "real" and not a.operator_dir:
        ap.error("--backend real necesita --operator-dir (interruptor del operador)")
    if a.backend == "real" and a.unattended:
        ap.error("--unattended no se permite con --backend real")
    audit = run_dir("service", a.backend)
    host, q_start = build_host(a, audit_dir=audit)
    print(f"Registro de auditoría en {audit}/audit.jsonl")
    if host.operator_dir:
        print(f"Interruptor del operador: touch {host.operator_dir}/armed para armar, rm para detener y desarmar. "
              f"Ahora: {'ARMADO' if host.armed() else 'DESARMADO'}")
    host.startup()
    try:
        serve(host, a.bind, a.port)
    except (KeyboardInterrupt, EOFError):
        print("\nservicio terminado")
    finally:
        host.shutdown(q_start)


if __name__ == "__main__":
    sys.exit(main())
