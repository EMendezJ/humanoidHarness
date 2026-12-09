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
import json
import sys
import threading

from robot_service import ToolError, DEFAULT_PORT, tool_catalog
from service_client import ServiceClient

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

def make_tools(listing):
    """MCP tools from the robot service's catalog: the high- and low-level tools."""
    return [{"name": t["name"], "description": t["description"], "inputSchema": t["inputSchema"]}
            for t in listing if t["level"] in ("high", "low")]


def _data_block(text, data):
    """The tool's data as a text block, unless the text already is that data as JSON (joint_state)."""
    if not data:
        return []
    try:
        if json.loads(text) == data:
            return []
    except ValueError:
        pass
    return [{"type": "text", "text": "datos: " + json.dumps(data, ensure_ascii=False)}]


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

    def listing(self):
        try:
            return self.robot().tools()
        except ToolError as e:
            self.log(f"sin servicio todavía ({e.message}); anuncio el catálogo con las dos manos")
            return [t.listing() for t in tool_catalog(("left", "right")).values()]

    # ------------------------------------------------------------ requests
    def handle(self, msg):
        method, mid = msg.get("method"), msg.get("id")
        if method == "initialize":
            v = (msg.get("params") or {}).get("protocolVersion") or PROTOCOL_VERSION
            self.send({"jsonrpc": "2.0", "id": mid, "result": {
                "protocolVersion": v, "capabilities": {"tools": {}},
                "serverInfo": {"name": "g1-robot", "version": "0.1.0"}, "instructions": INSTRUCTIONS}})
        elif method == "tools/list":
            self.send({"jsonrpc": "2.0", "id": mid, "result": {"tools": make_tools(self.listing())}})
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
                r = self.robot().call_raw(name, args)
                content = ([{"type": "text", "text": r.text}] if r.text else []) + _data_block(r.text, r.data) + \
                          [{"type": "image", "data": b, "mimeType": "image/jpeg"} for b in r.images]
                # No structuredContent: with it, Claude Code shows the model only that JSON and the images,
                # and drops the Spanish text. The data goes in the "datos:" text block instead.
                result = {"content": content or [{"type": "text", "text": "ok"}], "isError": False}
            except ToolError as e:
                hint = " Puedes reintentar con otros argumentos." if e.retry else ""
                why = f" ({e.reason})" if e.reason else ""
                result = {"content": [{"type": "text", "text": f"Error {e.code}{why}: {e.message}{hint}"}],
                          "isError": True}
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
