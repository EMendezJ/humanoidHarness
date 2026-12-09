"""MCP server (stdio) that gives an MCP agent, such as Claude Code, the robot service's tools.

This process only forwards calls to robot_service.py over ZMQ. The checks, the operator's arm
switch, the audit log and the stop live in the service, so the agent cannot change them.
Cancelling a tool call in the agent (Esc in Claude Code) sends a stop to the service.

    # 1. start the service (it owns the robot)
    MUJOCO_GL=egl python robot_service.py --backend sim --scene lata_vaso --viewer
    # 2. register this server in Claude Code (from the host, the code runs in the container)
    claude mcp add g1 -- docker exec -i vanttec-dev bash -lc \\
        'source /opt/ros/humble/setup.bash; source /opt/humanoid/venv/bin/activate; \\
         cd /vanttec/humanoide/humanoidHarness; python robot_mcp.py'

Options: --service host:port (default 127.0.0.1:55620). Protocol: MCP JSON-RPC over stdin/stdout,
tools only. stdout carries only protocol messages; logs go to stderr.
"""
import argparse
import base64
import json
import sys
import threading

import cv2
import numpy as np

from robot_service import ToolError, DEFAULT_PORT
from service_client import ServiceClient
from skills import annotate, WORKSPACE

PROTOCOL_VERSION = "2025-06-18"

INSTRUCTIONS = """Estas herramientas mueven un humanoide Unitree G1 con manos BrainCo Revo2, colgado de un \
arnés frente a una mesa a la altura de su cadera. La cámara de la cabeza da imágenes de 640x480 con una \
cuadrícula cada 80 px; x crece a la derecha y y hacia abajo.

Usa primero las herramientas de alto nivel: look, inspect_point, pick, place y home. pick y place calculan \
solos la trayectoria y el agarre. Usa move_tcp y set_hand solo cuando pick o place no sirven.

move_tcp usa el marco de la pelvis, en metros: x hacia adelante, y hacia la izquierda del robot, z hacia \
arriba (0 = pelvis, la mesa suele estar entre -0.10 y 0.0). Saca los puntos 3D de inspect_point. Cada \
movimiento pasa por la revisión de choques con el propio robot, la mesa y los objetos; si el robot se niega, \
lee el motivo y cambia el punto, la mano o el agarre.

Si una herramienta responde disarmed o stopped, no vuelvas a intentar: espera instrucciones de la persona. \
Antes de cada movimiento di en una frase qué vas a hacer."""

XY = {"x": {"type": "integer", "minimum": 0, "maximum": 639, "description": "Columna del píxel, 0-639"},
      "y": {"type": "integer", "minimum": 0, "maximum": 479, "description": "Fila del píxel, 0-479"}}
GRASP = {"type": "string", "enum": ["arriba", "lado"],
         "description": "arriba: palma hacia la mesa, envuelve la parte de arriba del objeto. "
                        "lado: palma de lado, rodea el cuerpo del objeto por su lado exterior."}


def _tool(name, description, props=None, required=()):
    return {"name": name, "description": description,
            "inputSchema": {"type": "object", "properties": props or {}, "required": list(required),
                            "additionalProperties": False}}


def make_tools(arms):
    hand = {"type": "string", "enum": ["auto", *arms],
            "description": "Mano a usar. auto = la del lado del objeto, o la única disponible."}
    w = WORKSPACE
    coord = lambda k, what: {"type": "number", "minimum": w[k][0], "maximum": w[k][1],
                             "description": f"{what}, en metros, marco de la pelvis ({w[k][0]} a {w[k][1]})"}
    return [
        _tool("look", "Toma una foto nueva de la cámara de la cabeza y reporta qué sostiene cada mano."),
        _tool("status", "Dice qué sostiene cada mano. No toma foto."),
        _tool("inspect_point", "Muestra un recorte ampliado x3 alrededor de un píxel y dice su posición 3D en el "
              "marco de la pelvis, la altura del objeto y qué mano lo alcanza. No mueve el robot.", XY, ["x", "y"]),
        _tool("pick", "Agarra el objeto que está en ese píxel: abre la mano, la lleva al objeto, cierra y lo "
              "levanta 10 a 20 cm. Regresa una foto nueva y si los dedos hicieron contacto.",
              {**XY, "hand": hand, "object": {"type": "string", "description": "Nombre corto del objeto"},
               "grasp": GRASP}, ["x", "y", "object"]),
        _tool("place", "Lleva el objeto sostenido sobre ese píxel, lo baja hasta la superficie, lo suelta y "
              "regresa el brazo a la pose de espera. Regresa una foto nueva.",
              {**XY, "hand": {**hand, "description": "Mano que sostiene el objeto (auto = la que tenga algo)."}},
              ["x", "y"]),
        _tool("home", "Lleva los brazos disponibles a la pose de espera (manos arriba, fuera de la vista)."),
        _tool("joint_state", "Lee el estado de los brazos: ángulos medidos y comandados (rad), posición (m) y "
              "orientación (grados) del punto de la herramienta en el marco de la pelvis, dedos (0 abierto, "
              "1 cerrado) y qué sostiene cada mano. No mueve el robot."),
        _tool("depth", "Imagen de profundidad de la cámara en colores (rojo cerca, azul lejos) y su rango en "
              "metros. No mueve el robot."),
        _tool("move_tcp", "Mueve el punto de la herramienta de una mano (entre los dedos, ~3.5 cm bajo la palma) "
              "a una posición 3D. Revisa choques con el robot, la mesa y los objetos antes de mover. "
              "Regresa una foto nueva y dónde quedó la mano.",
              {"x": coord("x", "Adelante"), "y": coord("y", "Izquierda (+) o derecha (-)"),
               "z": coord("z", "Altura sobre la pelvis"), "hand": hand, "grasp": GRASP,
               "pitch": {"type": "number", "minimum": -10, "maximum": 70,
                         "description": "Inclinación de los dedos hacia abajo, en grados (0 por defecto)"},
               "yaw": {"type": "number", "minimum": -60, "maximum": 60,
                       "description": "Giro de los dedos hacia el centro del cuerpo, en grados (0 por defecto)"},
               "mode": {"type": "string", "enum": ["free", "line"],
                        "description": "free: movimiento articular (por defecto). line: línea recta, para bajar "
                                       "o subir junto a un objeto."},
               "clear_radius": {"type": "number", "minimum": 0, "maximum": 0.08,
                                "description": "Radio en metros alrededor del objetivo donde la mano puede entrar "
                                               "junto a un objeto (como pick). 0 = no tocar nada (por defecto)."}},
              ["x", "y", "z"]),
        _tool("set_hand", "Pone los dedos de una mano en una posición. Abrir una mano que sostiene algo lo suelta. "
              "Cerrar con 'object' y con contacto en los dedos marca la mano como sosteniendo ese objeto.",
              {"hand": hand,
               "position": {"oneOf": [{"type": "string", "enum": ["open", "closed"]},
                                      {"type": "array", "items": {"type": "number", "minimum": 0, "maximum": 1},
                                       "minItems": 6, "maxItems": 6}],
                            "description": "open, closed, o 6 valores de 0 (abierto) a 1 (cerrado): rotación del "
                                           "pulgar, pulgar, índice, medio, anular, meñique."},
               "object": {"type": "string", "description": "Nombre del objeto que la mano agarra al cerrar"}},
              ["position"]),
    ]


GRID_TOOLS = {"look", "pick", "place", "home", "move_tcp", "set_hand"}   # full camera frames get the grid


def _image_content(b64, grid):
    if grid:
        img = cv2.imdecode(np.frombuffer(base64.standard_b64decode(b64), np.uint8), cv2.IMREAD_COLOR)
        if img.shape[:2] == (480, 640):
            img = annotate(img[:, :, ::-1])[:, :, ::-1]
            b64 = base64.standard_b64encode(cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 88])[1]).decode()
    return {"type": "image", "data": b64, "mimeType": "image/jpeg"}


class Server:
    def __init__(self, host, port):
        self.host, self.port = host, port
        self.client = None
        self.out_lock = threading.Lock()
        self.call_lock = threading.Lock()      # the service answers one tool call at a time
        self.running = {}                      # JSON-RPC id -> tool name, while it runs

    def log(self, s):
        print(f"[robot_mcp] {s}", file=sys.stderr, flush=True)

    def send(self, msg):
        with self.out_lock:
            sys.stdout.write(json.dumps(msg, ensure_ascii=False) + "\n")
            sys.stdout.flush()

    def robot(self):
        if self.client is None:
            self.client = ServiceClient(self.host, self.port, client="mcp")
            self.log(f"conectado al servicio {self.host}:{self.port} ({self.client.backend}, brazos {self.client.arms})")
        return self.client

    def arms(self):
        try:
            return self.robot().arms
        except ToolError as e:
            self.log(f"sin servicio todavía ({e.message}); anuncio las dos manos")
            return ("left", "right")

    # ------------------------------------------------------------ requests
    def handle(self, msg):
        method, mid = msg.get("method"), msg.get("id")
        if method == "initialize":
            v = (msg.get("params") or {}).get("protocolVersion") or PROTOCOL_VERSION
            self.send({"jsonrpc": "2.0", "id": mid, "result": {
                "protocolVersion": v, "capabilities": {"tools": {}},
                "serverInfo": {"name": "g1-robot", "version": "0.1.0"}, "instructions": INSTRUCTIONS}})
        elif method == "tools/list":
            self.send({"jsonrpc": "2.0", "id": mid, "result": {"tools": make_tools(self.arms())}})
        elif method == "tools/call":
            threading.Thread(target=self.call_tool, args=(mid, msg.get("params") or {}), daemon=True).start()
        elif method == "ping":
            self.send({"jsonrpc": "2.0", "id": mid, "result": {}})
        elif method == "notifications/cancelled":
            rid = (msg.get("params") or {}).get("requestId")
            if rid in self.running and self.client is not None:
                self.log(f"llamada {rid} ({self.running[rid]}) cancelada: mando stop al servicio")
                try:
                    self.client.stop()
                except ToolError as e:
                    self.log(f"el stop falló: {e.message}")
        elif mid is not None:
            self.send({"jsonrpc": "2.0", "id": mid, "error": {"code": -32601, "message": f"método {method} no existe"}})

    def call_tool(self, mid, params):
        name, args = params.get("name", ""), params.get("arguments") or {}
        with self.call_lock:
            self.running[mid] = name
            try:
                text, images = self.robot().call_raw(name, args)
                content = ([{"type": "text", "text": text}] if text else []) + \
                          [_image_content(b, name in GRID_TOOLS) for b in images]
                result = {"content": content or [{"type": "text", "text": "ok"}], "isError": False}
            except ToolError as e:
                hint = " Puedes reintentar con otros argumentos." if e.retry else ""
                result = {"content": [{"type": "text", "text": f"Error {e.code}: {e.message}{hint}"}], "isError": True}
            except Exception as e:      # a bug here must not kill the server
                self.log(f"falla en {name}: {e!r}")
                result = {"content": [{"type": "text", "text": f"Error internal: {e}"}], "isError": True}
            finally:
                self.running.pop(mid, None)
        self.send({"jsonrpc": "2.0", "id": mid, "result": result})

    def serve(self):
        for line in sys.stdin:
            line = line.strip()
            if not line:
                continue
            try:
                msg = json.loads(line)
            except json.JSONDecodeError:
                self.send({"jsonrpc": "2.0", "id": None, "error": {"code": -32700, "message": "JSON inválido"}})
                continue
            if isinstance(msg, dict):
                self.handle(msg)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--service", default=f"127.0.0.1:{DEFAULT_PORT}", help="host:puerto de robot_service.py")
    a = ap.parse_args()
    host, port = a.service.rsplit(":", 1)
    Server(host, int(port)).serve()


if __name__ == "__main__":
    main()
