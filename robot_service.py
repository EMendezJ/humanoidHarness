"""Robot service: the only process that commands the robot (sim, fake G1 or real G1).

An agent never touches the robot. It sends tool calls to this process, and this process checks each
call, asks the operator when required, runs it with motion.py and writes it to an audit log. The
limits live here, so no agent can change them:

  - arms that may move, joint speed (capped per backend) and the workspace box of motion.py,
  - the operator's arm switch: a motion runs only while <operator-dir>/armed exists, and removing the
    file in the middle of a motion freezes the arms (the agent's sandbox must not see that folder),
  - the operator's Enter before each motion (real robot, unless --auto),
  - Ctrl+C in this terminal or a "stop" on the control port freezes the arms where they are.

Every tool is declared once, in tool_catalog(): its description, its argument schema, its handler and
whether it moves the robot. robot_mcp.py and agent.py list the tools from that catalog.

    # simulation
    MUJOCO_GL=egl python robot_service.py --backend sim --scene lata_vaso
    # fake G1 over DDS (start fake_g1.py first)
    python robot_service.py --backend fake
    # real G1 hanging in debug mode
    python robot_service.py --backend real --iface eth0 --cam-host 127.0.0.1 --arms left \\
        --operator-dir ~/hh_operator
    touch ~/hh_operator/armed           # the operator arms the robot; rm it to stop and disarm

Protocol (ZMQ, JSON). Tool port (REQ/REP): {"tool": name, "args": {...}, "client": "..."} ->
{"ok": true, "text": str, "data": {...}, "images": [base64 JPEG]} or {"ok": false, "error": {"code",
"message", "retry", "reason"}}. text is for agents (Spanish); data holds the same facts as JSON values,
for controllers and tests. Control port = tool port + 1 (REQ/REP, answered while a tool runs):
{"op": "stop"}, {"op": "info"} or {"op": "tools"} (the catalog). service_client.py wraps both.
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
from dataclasses import dataclass
from typing import Callable, NamedTuple

import cv2
import numpy as np
import zmq

from kinematics import G1Kinematics
from motion import Motion, MotionError, OperatorRejected, Stopped, GRASPS, WORKSPACE, annotate
from hand_model import OPEN as HAND_OPEN, CLOSED as HAND_CLOSED
import skill_library

DEFAULT_PORT = 55620
SPEED_CAP = {"sim": 2.0, "fake": 1.0, "real": 1.0}   # rad/s; real = robot_real.MAX_TARGET_SPEED
SPEED_DEFAULT = {"sim": 1.0, "fake": 0.4, "real": 0.4}
IMG_W, IMG_H = 640, 480
HAND_PRESETS = {"open": HAND_OPEN, "closed": HAND_CLOSED}


class ToolError(Exception):
    """Error shape every client sees. retry: the agent can try again with other arguments. reason: with
    code "refused", what refused the call (motion.REASONS), so a controller reacts without reading the
    message."""
    def __init__(self, code, message, retry=False, reason=None):
        super().__init__(message)
        self.code, self.message, self.retry, self.reason = code, message, retry, reason

    def as_dict(self):
        return {"code": self.code, "message": self.message, "retry": self.retry, "reason": self.reason}


class ToolResult(NamedTuple):
    """What every tool returns. text: for agents, in Spanish. data: the same facts as JSON values.
    images: RGB arrays (base64 JPEG on the wire)."""
    text: str
    data: dict
    images: list


# ==================================================================== the tool catalog
@dataclass(frozen=True)
class Tool:
    name: str
    level: str          # high: plans the motion itself. low: direct control, same checks. internal: tests, recordings
    description: str    # what agents read, in Spanish
    params: dict        # JSON Schema properties; "default" fills an optional argument that is missing
    required: tuple
    run: Callable       # run(host, args) -> (text, data, images); args already checked against params
    moves: bool = False   # moves the robot: needs the operator switch, and a stop applies
    grid: bool = False    # the full camera frames it returns get the pixel grid that agents point with

    def schema(self):
        return {"type": "object", "properties": self.params, "required": list(self.required),
                "additionalProperties": False}

    def listing(self):
        return {"name": self.name, "level": self.level, "description": self.description,
                "inputSchema": self.schema()}


def _look(h, a):
    return h.motion.status(), {"hands": h.motion.hands()}, [h.motion.look()]


def _status(h, a):
    return h.motion.status(), {"hands": h.motion.hands()}, []


def _inspect_point(h, a):
    return h.motion.inspect_point(a["x"], a["y"])


def _find_objects(h, a):
    return h.motion.find_objects(a["text"])


def _pick(h, a):
    return h.motion.pick(a["x"], a["y"], a["hand"], a["object"], a["grasp"])


def _place(h, a):
    return h.motion.place(a["x"], a["y"], a["hand"])


def _home(h, a):
    return h.motion.home()


def _joint_state(h, a):
    js = _plain(h.motion.joint_state())
    return json.dumps(js), js, []


def _depth(h, a):
    return h.motion.depth_view()


def _move_tcp(h, a):
    p = [float(a["x"]), float(a["y"]), float(a["z"])]
    return h.motion.move_tcp(h.one_hand(a["hand"]), p, a["grasp"], float(a["pitch"]), float(a["yaw"]), a["mode"],
                             float(a["clear_radius"]))


def _set_hand(h, a):
    pos = a["position"]
    q6 = HAND_PRESETS[pos] if isinstance(pos, str) else np.array(pos, float)
    return h.motion.set_hand_to(h.one_hand(a["hand"]), q6, a["object"])


class _HostClient:
    """ServiceClient's surface over the ToolHost itself: a skill run by the run_skill tool calls the tools
    in-process, each with its own checks and audit record (client "skill:<name>")."""

    def __init__(self, host, skill):
        self.host, self.skill, self.backend = host, skill, host.backend

    def tools(self):
        return [t for t in self.host.tools() if t["name"] != "run_skill"]

    def info(self):
        return {"sim": self.host.sim_info}

    def call(self, name, args=None):
        if self.host.stop.is_set():
            raise ToolError("stopped", f"se pidió detener la skill {self.skill} antes de '{name}'. Espera "
                                       f"nuevas instrucciones.")
        return self.host.call(name, args, client=f"skill:{self.skill}")


def _run_skill(h, a):
    name = a["name"]
    skills = skill_library.verified_skills()
    if name not in skills:
        raise ToolError("bad_request", f"no hay una skill verificada '{name}'; hay: {sorted(skills) or 'ninguna'}")
    try:
        args = json.loads(a["args"] or "{}")
    except ValueError:
        args = None
    if not isinstance(args, dict):
        raise ToolError("bad_request", "'args' debe ser un objeto JSON, p. ej. '{\"color\": \"verde\"}' o '{}'")
    if h.skill:
        raise ToolError("bad_request", f"ya corre la skill {h.skill}")
    h.stop.clear()
    h.skill = name
    try:
        rec, exc = skill_library.run_once(skills[name], _HostClient(h, name), args, log=h.log, record=h.skill_log)
    finally:
        h.skill = None
    if isinstance(exc, ToolError):
        raise ToolError(exc.code, f"la skill {name} se detuvo: {exc.message}", exc.retry, exc.reason)
    if not rec["ok"]:
        raise ToolError("refused", f"la skill {name} falló: {rec['error'].splitlines()[0]}", retry=True,
                        reason="skill_failed")
    text = (f"La skill {name} terminó bien: {rec['calls']} llamadas en {rec['seconds']} s. Resultado: "
            f"{json.dumps(_plain(rec['result']), ensure_ascii=False)}. {h.motion.status()}")
    data = {"skill": name, "result": rec["result"], "seconds": rec["seconds"], "calls": rec["calls"],
            "hands": h.motion.hands()}
    return text, data, [h.motion.look()]


def _camera_info(h, a):
    _, _, K = h.robot.rgbd()
    data = {"K": np.asarray(K).tolist(), "width": IMG_W, "height": IMG_H}
    return json.dumps(data), data, []


def _sim_objects(h, a):
    if not hasattr(h.robot, "object_positions"):
        raise ToolError("bad_request", "sim_objects solo existe en la simulación")
    data = {k: np.asarray(v).tolist() for k, v in h.robot.object_positions().items()}
    return json.dumps(data), data, []


def _feed(h, a):
    if hasattr(h.robot, "feed_add"):
        h.robot.feed_add(a["kind"], a["text"][:4000], a["hold"])
    return "", {}, []


def _skill_tool():
    """run_skill, when code/ has verified skills (read when the service starts)."""
    skills = skill_library.verified_skills()
    if not skills:
        return []
    listing = " ".join(f"[{n}] {skill_library.describe(d)}" for n, d in skills.items())
    return [Tool("run_skill", "high",
                 "Corre una skill verificada: un programa sin IA que repite una tarea que ya funcionó, más rápido y "
                 "sin costo de modelo. Úsala cuando la tarea o un paso de ella coincide con una skill. Si falla, "
                 "el error dice en qué paso. Skills: " + listing,
                 {"name": {"type": "string", "enum": sorted(skills), "description": "Nombre de la skill"},
                  "args": {"type": "string", "maxLength": 400, "default": "{}",
                           "description": "Argumentos de la skill como objeto JSON, p. ej. '{\"color\": \"verde\"}'; "
                                          "'{}' para usar los de por defecto"}},
                 ("name",), _run_skill, grid=True)]


def tool_catalog(arms):
    """name -> Tool, for a session in which the arms `arms` can move."""
    xy = {"x": {"type": "integer", "minimum": 0, "maximum": IMG_W - 1, "description": f"Columna del píxel, 0-{IMG_W - 1}"},
          "y": {"type": "integer", "minimum": 0, "maximum": IMG_H - 1, "description": f"Fila del píxel, 0-{IMG_H - 1}"}}
    hand = {"type": "string", "enum": ["auto", *arms], "default": "auto",
            "description": "Mano a usar. auto = la del lado del objeto, o la única disponible. Elige una "
                           "explícitamente si el destino queda del otro lado."}
    grasp = {"type": "string", "enum": list(GRASPS), "default": "arriba",
             "description": "arriba: palma hacia la mesa, envuelve la parte de arriba del objeto. "
                            "lado: palma de lado, rodea el cuerpo del objeto por su lado exterior."}
    obj = {"type": "string", "minLength": 1, "maxLength": 40, "description": "Nombre corto del objeto"}

    def coord(k, what):
        lo, hi = WORKSPACE[k]
        return {"type": "number", "minimum": lo, "maximum": hi,
                "description": f"{what}, en metros, marco de la pelvis ({lo} a {hi})"}

    tools = [
        Tool("look", "high", "Toma una foto nueva de la cámara de la cabeza y reporta qué sostiene cada mano.",
             {}, (), _look, grid=True),
        Tool("status", "high", "Dice qué sostiene cada mano. No toma foto.", {}, (), _status),
        Tool("inspect_point", "high",
             "Muestra un recorte ampliado x3 alrededor de un píxel, con una cruz, y dice su posición 3D en el marco "
             "de la pelvis, la altura del objeto y qué mano lo alcanza. No mueve el robot.",
             xy, ("x", "y"), _inspect_point),
        Tool("find_objects", "high",
             "Busca los objetos que sobresalen de la mesa (2.5 cm o más) y los numera de izquierda a derecha. Para "
             "cada uno da el píxel para pick, la posición 3D, el alto, el ancho, el color y qué mano lo alcanza. "
             "La foto marca cada objeto con su número. No mueve el robot.",
             {"text": {"type": "string", "maxLength": 80, "default": "",
                       "description": "Opcional: descripción del objeto buscado, p. ej. 'lata verde'. Marca los "
                                      "objetos de ese color como 'coincide'."}},
             (), _find_objects, grid=True),
        Tool("pick", "high",
             "Agarra el objeto que está en ese píxel: abre la mano, la lleva sobre el objeto, cierra y lo levanta "
             "10 a 20 cm (más si hay objetos altos cerca). Regresa una foto nueva y si los dedos hicieron contacto.",
             {**xy, "hand": hand, "object": obj, "grasp": grasp}, ("x", "y", "object"), _pick, moves=True, grid=True),
        Tool("place", "high",
             "Lleva el objeto sostenido sobre ese píxel, lo baja hasta la superficie, lo suelta y regresa el brazo "
             "a la pose de espera. Regresa una foto nueva.",
             {**xy, "hand": {**hand, "description": "Mano que sostiene el objeto (auto = la que tenga algo)."}},
             ("x", "y"), _place, moves=True, grid=True),
        Tool("home", "high",
             "Lleva los brazos disponibles a la pose de espera (manos arriba, fuera de la vista de la cámara).",
             {}, (), _home, moves=True, grid=True),
        Tool("joint_state", "low",
             "Lee el estado de los brazos: ángulos medidos y comandados (rad), posición (m) y orientación (grados) "
             "del punto de la herramienta en el marco de la pelvis, dedos (0 abierto, 1 cerrado) y qué sostiene "
             "cada mano. No mueve el robot.", {}, (), _joint_state),
        Tool("depth", "low",
             "Imagen de profundidad de la cámara en colores (rojo cerca, azul lejos) y su rango en metros. "
             "No mueve el robot.", {}, (), _depth),
        Tool("move_tcp", "low",
             "Mueve el punto de la herramienta de una mano (entre los dedos, ~3.5 cm bajo la palma) a una posición "
             "3D. Revisa choques con el robot, la mesa y los objetos antes de mover. Regresa una foto nueva y "
             "dónde quedó la mano.",
             {"x": coord("x", "Adelante"), "y": coord("y", "Izquierda (+) o derecha (-)"),
              "z": coord("z", "Altura sobre la pelvis"), "hand": hand, "grasp": grasp,
              "pitch": {"type": "number", "minimum": -10, "maximum": 70, "default": 0.0,
                        "description": "Inclinación de los dedos hacia abajo, en grados (0 por defecto)"},
              "yaw": {"type": "number", "minimum": -60, "maximum": 60, "default": 0.0,
                      "description": "Giro de los dedos hacia el centro del cuerpo, en grados (0 por defecto)"},
              "mode": {"type": "string", "enum": ["free", "line"], "default": "free",
                       "description": "free: movimiento articular (por defecto). line: línea recta, para bajar o "
                                      "subir junto a un objeto."},
              "clear_radius": {"type": "number", "minimum": 0, "maximum": 0.08, "default": 0.0,
                               "description": "Radio en metros alrededor del objetivo donde la mano puede entrar "
                                              "junto a un objeto (como pick). 0 = no tocar nada (por defecto)."}},
             ("x", "y", "z"), _move_tcp, moves=True, grid=True),
        Tool("set_hand", "low",
             "Pone los dedos de una mano en una posición. Abrir una mano que sostiene algo lo suelta. Cerrar con "
             "'object' y con contacto en los dedos marca la mano como sosteniendo ese objeto.",
             {"hand": hand,
              "position": {"oneOf": [{"type": "string", "enum": list(HAND_PRESETS)},
                                     {"type": "array", "items": {"type": "number", "minimum": 0, "maximum": 1},
                                      "minItems": 6, "maxItems": 6}],
                           "description": "open, closed, o 6 valores de 0 (abierto) a 1 (cerrado): rotación del "
                                          "pulgar, pulgar, índice, medio, anular, meñique."},
              "object": {**obj, "description": "Nombre del objeto que la mano agarra al cerrar"}},
             ("position",), _set_hand, moves=True, grid=True),
        *_skill_tool(),
        Tool("camera_info", "internal", "Matriz K de la cámara y tamaño de la imagen.", {}, (), _camera_info),
        Tool("sim_objects", "internal", "Posición real de cada objeto, solo en la simulación (pruebas).",
             {}, (), _sim_objects),
        Tool("feed", "internal", "Texto para el panel de razonamiento de las grabaciones de la simulación. "
             "No mueve nada.",
             {"kind": {"type": "string", "minLength": 1, "maxLength": 16},
              "text": {"type": "string", "minLength": 0, "maxLength": 1_000_000, "default": ""},
              "hold": {"type": "boolean", "default": True}},
             ("kind",), _feed),
    ]
    return {t.name: t for t in tools}


# ==================================================================== argument checks
# Only the JSON Schema keywords the catalog uses: type, enum, oneOf, minimum/maximum, minLength/maxLength,
# items, minItems/maxItems.
def _valid(v, spec):
    if "oneOf" in spec:
        return any(_valid(v, s) for s in spec["oneOf"])
    t = spec["type"]
    if t == "boolean":
        return isinstance(v, bool)
    if t == "string":
        return (isinstance(v, str) and spec.get("minLength", 1) <= len(v) <= spec["maxLength"]
                if "enum" not in spec else isinstance(v, str) and v in spec["enum"])
    if t == "array":
        return (isinstance(v, list) and spec["minItems"] <= len(v) <= spec["maxItems"]
                and all(_valid(x, spec["items"]) for x in v))
    number = isinstance(v, (int, float)) and not isinstance(v, bool)
    if t == "integer":
        number = number and isinstance(v, int)
    return number and spec["minimum"] <= v <= spec["maximum"]     # NaN fails here too


def _expected(spec):
    """What spec accepts, in the words of the bad_request message."""
    if "oneOf" in spec:
        return " o ".join(_expected(s) for s in spec["oneOf"])
    t = spec["type"]
    if "enum" in spec:
        return f"uno de {spec['enum']}"
    if t == "boolean":
        return "true o false"
    if t == "integer":
        return f"un entero entre {spec['minimum']} y {spec['maximum']}"
    if t == "number":
        return f"un número entre {spec['minimum']} y {spec['maximum']}"
    if t == "string":
        return f"texto de {spec.get('minLength', 1)} a {spec['maxLength']} caracteres"
    it = spec["items"]
    return f"una lista de {spec['minItems']} números entre {it['minimum']} y {it['maximum']}"


def check_args(tool, args):
    """The arguments of a call to `tool`, checked against its schema and completed with the defaults.
    Raises ToolError bad_request."""
    unknown = sorted(set(args) - set(tool.params))
    if unknown:
        raise ToolError("bad_request", f"{tool.name} no tiene los argumentos {unknown}; usa {sorted(tool.params)}")
    out = {}
    for key, spec in tool.params.items():
        if key not in args:
            if key in tool.required:
                raise ToolError("bad_request", f"falta '{key}': debe ser {_expected(spec)}")
            out[key] = spec.get("default")
        elif not _valid(args[key], spec):
            raise ToolError("bad_request", f"'{key}' debe ser {_expected(spec)}")
        else:
            out[key] = args[key]
    return out


FLOAT_DECIMALS = 4      # 0.1 mm for meters; keeps the data short for agents


def _plain(x):
    """x with numpy values turned into JSON values, and floats rounded to FLOAT_DECIMALS."""
    if isinstance(x, dict):
        return {str(k): _plain(v) for k, v in x.items()}
    if isinstance(x, (list, tuple)):
        return [_plain(v) for v in x]
    if isinstance(x, np.ndarray):
        return _plain(x.tolist())
    if isinstance(x, np.generic):
        return _plain(x.item())
    if isinstance(x, float):
        return round(x, FLOAT_DECIMALS)
    return x


# ==================================================================== the tool host
class ToolHost:
    """Runs the catalog's tools on Motion with the service's checks. serve() puts it behind ZMQ; tests can
    also call it in-process. Agents always go through the service (ADR-0001)."""

    def __init__(self, motion, backend, operator_dir=None, audit_dir=None, log=print, unattended=False):
        """unattended (sim and fake only): no Enter at start-up and no lowering at the end."""
        if unattended and backend == "real":
            raise ValueError("unattended no se permite con el robot real")
        self.motion, self.robot, self.backend = motion, motion.robot, backend
        self.unattended = unattended
        self.sim_info = None    # sim: {scene, seed, depth_shift, tcp_error}, reported by the "info" control op
        self.skill = None       # the skill run_skill is running: one stop covers all of its motions
        self.skill_log = True   # run_skill appends each run to code/<task>/runs.jsonl (off in tests)
        self.arms = tuple(motion.arms)
        self.catalog = tool_catalog(self.arms)
        self.operator_dir = os.path.expanduser(operator_dir) if operator_dir else None
        self.audit_dir = audit_dir
        self.stop = motion.stop if motion.stop is not None else threading.Event()
        motion.stop = self.stop
        self.log = log
        self.busy = None
        self.n_img = 0
        if self.operator_dir:
            os.makedirs(self.operator_dir, exist_ok=True)
        if audit_dir:
            os.makedirs(audit_dir, exist_ok=True)

    def tools(self):
        """The catalog as agents see it: every tool but the internal ones."""
        return [t.listing() for t in self.catalog.values() if t.level != "internal"]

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
        """Returns a ToolResult. Raises ToolError."""
        args = dict(args or {})
        t0 = time.time()
        try:
            tool = self.catalog.get(name)
            if tool is None:
                raise ToolError("bad_request", f"herramienta desconocida '{name}'")
            checked = check_args(tool, args)
            if tool.moves:
                text, data, images = self._run_motion(name, tool.run, self, checked)
                data = {**data, "hands": self.motion.hands()}
                if name != "home":
                    text += " " + self.motion.status()
            else:
                text, data, images = self._run(tool.run, self, checked)
            data = _plain(data)
        except ToolError as e:
            self._audit(client, name, args, t0, error=e)
            raise
        self._audit(client, name, args, t0, text=text, data=data, images=images)
        if tool.grid:
            images = [annotate(i) if i.shape[:2] == (IMG_H, IMG_W) else i for i in images]
        return ToolResult(text, data, list(images))

    def one_hand(self, side):
        """Low-level tools name one hand; auto is allowed only when one arm can move."""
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
        except MotionError as e:
            raise ToolError("refused", str(e), retry=True, reason=e.reason)
        except Exception as e:
            traceback.print_exc()
            raise ToolError("internal", f"falla interna del robot: {e}")

    def _run_motion(self, name, fn, *a):
        if not self.armed():
            raise ToolError("disarmed", "el robot está desarmado: el operador debe armarlo antes de mover. "
                                        "Espera instrucciones.")
        if self.skill is None:      # inside a skill, a stop between two motions must stop the next one too
            self.stop.clear()
        done = threading.Event()
        if self.operator_dir:
            threading.Thread(target=self._watch_arm_switch, args=(done,), daemon=True).start()
        self.busy = name
        try:
            return fn(*a)
        except ToolError:
            raise
        except KeyboardInterrupt:       # Ctrl+C in the terminal that runs this host
            self.freeze()
            raise ToolError("stopped", "el operador detuvo el movimiento con Ctrl+C; los brazos quedaron quietos "
                                       "donde estaban. Espera nuevas instrucciones.")
        except Stopped as e:
            reason = "" if self.armed() else " (el operador desarmó el robot)"
            raise ToolError("stopped", f"{e}{reason}. Espera nuevas instrucciones.")
        except OperatorRejected as e:
            raise ToolError("rejected", str(e))
        except MotionError as e:
            raise ToolError("refused", str(e), retry=True, reason=e.reason)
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
        self.robot.command_arm(q, self.motion.kin.gravity_tau(q))
        self.log("[detenido: brazos quietos en su posición actual]")

    # ------------------------------------------------------------ audit log
    def _audit(self, client, name, args, t0, text=None, data=None, images=(), error=None):
        if not self.audit_dir or name == "feed":
            return
        files = []
        for img in images or ():
            self.n_img += 1
            f = f"img_{self.n_img:04d}.jpg"
            cv2.imwrite(os.path.join(self.audit_dir, f), img[:, :, ::-1], [cv2.IMWRITE_JPEG_QUALITY, 88])
            files.append(f)
        rec = dict(t=t0, dt=round(time.time() - t0, 3), client=client, tool=name, args=args,
                   ok=error is None, text=text, data=data, images=files, error=error.as_dict() if error else None)
        with open(os.path.join(self.audit_dir, "audit.jsonl"), "a") as f:
            f.write(json.dumps(rec, ensure_ascii=False, default=str) + "\n")

    # ------------------------------------------------------------ real robot start and end
    def startup(self):
        """Real robot: raise the working arm(s) to the ready pose with the table away."""
        if self.backend == "sim":
            self.motion.home()          # start with the hands up and out of the camera's view
            return
        motion = self.motion
        print("Subiendo el brazo a la pose de espera (mesa lejos)...")
        for side in self.arms:
            try:
                motion._play(side, motion.route(side, motion.ready_q[side]))
            except MotionError as e:
                print(f"No subo el brazo {side}: {e}")
                raise SystemExit(1)
        if not self.unattended:
            input("Brazo arriba. Acomoda la mesa y el objeto y presiona Enter para empezar: ")

    def shutdown(self, q_start):
        """Real robot: once this process exits nothing commands the arms, so lower them first."""
        if self.backend != "sim" and not self.unattended:
            motion = self.motion
            try:
                if input("\nAleja la mesa y presiona Enter para bajar el brazo a como estaba al inicio "
                         "(q = dejarlo donde está): ").strip().lower() != "q":
                    self.stop.clear()
                    for side, sl in (("left", slice(0, 7)), ("right", slice(7, 14))):
                        if side in self.arms:
                            motion._play(side, motion.route(side, motion.ready_q[side]))
                            motion._play(side, motion.route(side, q_start[sl]))
            except (KeyboardInterrupt, EOFError):
                pass
            except MotionError as e:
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
    ap.add_argument("--no-skill-log", action="store_true", help="run_skill no anota en code/<task>/runs.jsonl (pruebas)")
    ap.add_argument("--depth-shift", type=int, default=0,
                    help="sim: la depth se corre PX píxeles a la derecha del color (error del robot real; 8 px ~ 1 cm)")
    ap.add_argument("--tcp-error", type=lambda t: [float(x) for x in t.split(",")],
                    help="sim: DX,DY,DZ (m, marco del TCP) entre el punto de la herramienta real y el del modelo")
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
    """Robot + Motion + ToolHost from the add_backend_args options. Returns (host, q_start)."""
    kin = G1Kinematics()
    arms = ("left", "right") if a.arms == "both" else (a.arms,)
    if a.backend == "sim":
        from robot_sim import SimRobot
        robot = SimRobot(kin, realtime=a.viewer or a.realtime, viewer=a.viewer, scene=a.scene, seed=a.seed)
        if a.depth_shift or a.tcp_error:
            from robot_sim import inject_errors
            inject_errors(robot, a.depth_shift, a.tcp_error)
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
    motion = Motion(robot, kin, table_z=a.table_z, max_qd=speed, confirm=make_confirm(a.view) if ask else None,
                    log=log, arms=arms, segmenter=segmenter, stop=threading.Event())
    host = ToolHost(motion, a.backend, operator_dir=a.operator_dir, audit_dir=audit_dir, log=log,
                    unattended=a.unattended)
    host.skill_log = not a.no_skill_log
    if a.backend == "sim":
        host.sim_info = dict(scene=a.scene, seed=a.seed, depth_shift=a.depth_shift, tcp_error=a.tcp_error)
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
        elif op == "tools":
            sock.send_json({"ok": True, "tools": host.tools()})
        else:
            sock.send_json({"ok": False, "error": {"code": "bad_request", "message": f"op desconocida {op}",
                                                   "retry": False}})


def serve(host, bind, port):
    ctx = zmq.Context.instance()
    info = {"backend": host.backend, "arms": list(host.arms), "speed": host.motion.max_qd,
            "operator_switch": host.operator_dir is not None, "sim": host.sim_info}
    threading.Thread(target=_control_loop, args=(host, ctx, f"tcp://{bind}:{port + 1}", info), daemon=True).start()
    sock = ctx.socket(zmq.REP)
    sock.bind(f"tcp://{bind}:{port}")
    poller = zmq.Poller()
    poller.register(sock, zmq.POLLIN)
    print(f"Servicio del robot [{host.backend}] en tcp://{bind}:{port} (control {port + 1}). "
          f"Brazos: {', '.join(host.arms)}. Velocidad {host.motion.max_qd} rad/s. Ctrl+C sin movimiento = salir.")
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
            r = host.call(name, args, client)
            reply = {"ok": True, "text": r.text, "data": r.data, "images": [_encode(i) for i in r.images]}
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
    sys.modules["robot_service"] = sys.modules["__main__"]   # one ToolError class for modules that import us
    sys.exit(main())
