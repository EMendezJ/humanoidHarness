"""MCP server that gives an MCP agent, such as Claude Code or FreeHand, the robot service's tools.

This process only forwards calls to robot_service.py over ZMQ. The checks, the operator's arm
switch, the audit log and the stop live in the service, so the agent cannot change them.
Cancelling a tool call in the agent (Esc in Claude Code) sends a stop to the service.

    # 1. start the service (it owns the robot)
    MUJOCO_GL=egl python robot_service.py --backend sim --scene lata_vaso --viewer
    # 2. register this server in Claude Code (from the host, the code runs in the container)
    claude mcp add g1 -- docker exec -i vanttec-dev bash -lc \\
        'source /opt/ros/humble/setup.bash; source /opt/humanoid/venv/bin/activate; \\
         cd /vanttec/humanoide/humanoidHarness; python robot_mcp.py'

Sandbox mode (the benchmark, docs/BENCHMARK.md): --workspace DIR starts its own sim service and adds the
workspace tools reset_scene, try_skill, verify_skill and skill_status, which run the skills in DIR/code.
--http HOST:PORT serves MCP over HTTP (POST /mcp), so an agent in another container reaches the robot through
one URL and sees no file of this repo:

    python robot_mcp.py --workspace bench/claude-code/opus --scene cajon --http 172.17.0.1:55700 \\
        --service-port 55710 --log runs/bench/.../mcp_calls.jsonl

Options: --service host:port (default 127.0.0.1:55620, without --workspace). Protocol: MCP JSON-RPC, tools
only. In stdio mode stdout carries only protocol messages; logs go to stderr.
"""
import argparse
import json
import os
import signal
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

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

WORKSPACE_INSTRUCTIONS = """

Este robot está en simulación, en un sandbox de skills. Además de las herramientas del robot tienes \
reset_scene (vuelve la escena al inicio), try_skill (corre una vez code/<tarea>/controller.py contra esta \
escena), verify_skill (lo prueba en escenas nuevas de la simulación) y skill_status (estado de confianza de \
cada skill). Después de cada run_skill que termine bien, revisa la tarea y llama confirm_run. Las \
instrucciones completas están en AGENTS.md de tu carpeta de trabajo."""


def make_tools(listing):
    """MCP tools from the robot service's catalog: the high- and low-level tools."""
    return [{"name": t["name"], "description": t["description"], "inputSchema": t["inputSchema"]}
            for t in listing if t["level"] in ("high", "low", "agent")]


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


def _text(s):
    return {"content": [{"type": "text", "text": s}], "isError": False}


# ==================================================================== workspace (sandbox) mode
class Workspace:
    """The skill sandbox: its own sim service, and tools that run the skills in <dir>/code."""

    VERIFY_SEEDS = 3      # most seeds per verify_skill call; the benchmark's hidden seeds start at 100

    def __init__(self, root, scene, seed, service_port, verify_port, viewer, audit_dir, log):
        from robot_sim import SCENES, FURNITURE_SCENES
        self.root, self.code = os.path.abspath(root), os.path.join(os.path.abspath(root), "code")
        os.makedirs(self.code, exist_ok=True)
        self.scenes = sorted(SCENES) + sorted(FURNITURE_SCENES)
        self.scene, self.seed = scene, seed
        self.service_port, self.verify_port = service_port, verify_port
        self.viewer, self.audit_dir, self.log = viewer, audit_dir, log
        self.svc, self.resets = None, 0
        self.start()

    def start(self):
        from service_client import LocalService
        if self.svc:
            self.svc.close()
        extra = ["--depth-shift", "8", "--skills-dir", self.code, "--no-ask-operator"]
        if self.audit_dir:
            extra += ["--audit-dir", os.path.join(self.audit_dir, f"live_{self.resets:02d}_{self.scene}")]
        if self.viewer:
            extra += ["--viewer"]
        self.svc = LocalService(self.service_port, "sim", self.scene, self.seed, 0.5, extra=extra)
        self.resets += 1
        self.log(f"servicio sim propio: escena {self.scene}, semilla {self.seed}, puerto {self.service_port}")

    def close(self):
        if self.svc:
            self.svc.close()

    def tools(self):
        task = {"type": "string", "pattern": "^[a-z][a-z0-9_]{1,40}$",
                "description": "Nombre de la skill: la carpeta code/<task>/ de tu carpeta de trabajo"}
        args = {"type": "string", "maxLength": 400, "default": "{}",
                "description": "Argumentos de main() como objeto JSON, p. ej. '{\"color\": \"rojo\"}'"}
        scene = {"type": "string", "enum": self.scenes}
        return [
            {"name": "reset_scene", "description":
                "Reinicia la simulación: la escena vuelve al inicio (objetos y muebles en su lugar, manos arriba). "
                "Úsala para repetir un intento desde cero. Responde el diccionario que reciben before y after en "
                "check() (posiciones y estado de los muebles, verdad de la simulación).",
             "inputSchema": {"type": "object", "properties": {
                 "scene": {**scene, "description": f"Escena; por defecto la actual ({self.scene})"},
                 "seed": {"type": "integer", "minimum": 0, "maximum": 99,
                          "description": "Semilla: mueve un poco los objetos. Por defecto la actual"}},
                 "additionalProperties": False}},
            {"name": "try_skill", "description":
                "Corre una vez code/<task>/controller.py contra esta escena, desde donde esté ahora. Responde si "
                "funcionó, el error, cada llamada que hizo el controlador y el resultado de check(). No cuenta "
                "para verificar la skill.",
             "inputSchema": {"type": "object", "properties": {"task": task, "args": args},
                             "required": ["task"], "additionalProperties": False}},
            {"name": "verify_skill", "description":
                "Verifica code/<task>/controller.py: lo corre en una simulación nueva por cada escena y semilla, "
                "con 8 px de error de profundidad, y anota cada corrida en code/<task>/runs.jsonl. La skill queda "
                "verificada con 2 corridas OK seguidas del mismo controller.py. Tarda alrededor de 1 a 2 minutos "
                "por corrida. No cambia la escena de tus pruebas.",
             "inputSchema": {"type": "object", "properties": {
                 "task": task, "args": args,
                 "scenes": {"type": "array", "items": scene, "minItems": 1, "maxItems": 3,
                            "description": "Escenas donde se prueba"},
                 "seeds": {"type": "integer", "minimum": 1, "maximum": self.VERIFY_SEEDS, "default": 2,
                           "description": "Semillas por escena (0, 1, ...)"}},
                 "required": ["task", "scenes"], "additionalProperties": False}},
            {"name": "skill_status", "description":
                "Lista las skills de code/ con su estado de confianza (new, trusted o broken, de las corridas de "
                "run_skill que revisaste con confirm_run) y si pasaron verify_skill en la simulación.",
             "inputSchema": {"type": "object", "properties": {}, "additionalProperties": False}},
        ]

    def names(self):
        return {t["name"] for t in self.tools()}

    def call(self, name, a):
        """(text, data) of a workspace tool; raises ToolError("bad_request") on bad arguments."""
        return getattr(self, "_" + name)(a)

    # ------------------------------------------------------------ the tools
    def _task_dir(self, a):
        task = a.get("task", "")
        d = os.path.join(self.code, task)
        if not task.replace("_", "").isalnum() or not os.path.exists(os.path.join(d, "controller.py")):
            raise ToolError("bad_request", f"no existe code/{task}/controller.py en tu carpeta de trabajo")
        return d

    @staticmethod
    def _args(a):
        try:
            args = json.loads(a.get("args") or "{}")
        except ValueError:
            args = None
        if not isinstance(args, dict):
            raise ToolError("bad_request", "'args' debe ser un objeto JSON, p. ej. '{}'")
        return args

    def _truth(self):
        return self.svc.client.call("sim_objects").data

    def _reset_scene(self, a):
        scene, seed = a.get("scene") or self.scene, a.get("seed", self.seed)
        if scene not in self.scenes:
            raise ToolError("bad_request", f"escena '{scene}' no existe; hay: {self.scenes}")
        self.scene, self.seed = scene, seed
        self.start()
        truth = self._truth()
        return (f"Escena {scene} (semilla {seed}) reiniciada. Así llegan before y after a check() en esta "
                f"escena (verdad de la simulación, solo para check): {json.dumps(truth)}",
                {"scene": scene, "seed": seed})

    def _try_skill(self, a):
        from skill_library import run_once
        d, args = self._task_dir(a), self._args(a)
        lines = []
        client = ServiceClient("127.0.0.1", self.service_port, client="skill:try")
        rec, _ = run_once(d, client, args, log=lines.append, record=False)
        head = "OK" if rec["ok"] else "FALLÓ"
        text = (f"{head}: {rec['calls']} llamadas en {rec['seconds']} s. "
                + (f"Error: {rec['error']}\n" if rec["error"] else "")
                + f"Resultado de main: {json.dumps(rec.get('result'), ensure_ascii=False, default=str)}\n"
                + "Llamadas:\n" + "\n".join(lines[-80:]))
        return text, {"ok": rec["ok"], "error": rec["error"], "calls": rec["calls"], "seconds": rec["seconds"]}

    def _verify_skill(self, a):
        from service_client import LocalService
        from skill_library import run_once, status
        d, args = self._task_dir(a), self._args(a)
        scenes = a.get("scenes") or [self.scene]
        bad = [s for s in scenes if s not in self.scenes]
        if bad:
            raise ToolError("bad_request", f"escenas que no existen: {bad}; hay: {self.scenes}")
        seeds = max(1, min(int(a.get("seeds", 2)), self.VERIFY_SEEDS))
        out, runs = [], []
        for scene in scenes:
            for seed in range(seeds):
                svc = LocalService(self.verify_port, "sim", scene, seed, 0.5, extra=["--depth-shift", "8"])
                try:
                    lines = []
                    rec, _ = run_once(d, svc.client, args, log=lines.append)
                finally:
                    svc.close()
                runs.append(dict(scene=scene, seed=seed, ok=rec["ok"], error=rec["error"], seconds=rec["seconds"]))
                out.append(f"{'OK ' if rec['ok'] else 'FALLÓ'} {scene} semilla {seed}: {rec['calls']} llamadas en "
                           f"{rec['seconds']} s" + (f"\n  Error: {rec['error']}\n  Últimas llamadas:\n"
                                                     + "\n".join(lines[-12:]) if rec["error"] else ""))
        ok, good, n = status(d)
        out.append(f"code/{os.path.basename(d)}: {'verificada' if ok else 'sin verificar'} ({good} de {n} corridas "
                   f"OK con el controller.py actual)")
        return "\n".join(out), {"verified": ok, "runs": runs}

    def _skill_status(self, a):
        from skill_library import status, trust, TRUST_RUNS
        rows, data = [], {}
        for t in sorted(os.listdir(self.code)):
            d = os.path.join(self.code, t)
            if os.path.exists(os.path.join(d, "controller.py")):
                ok, good, n = status(d)
                tr = trust(d)
                data[t] = {**tr, "verified": ok, "ok_runs": good, "runs_verify": n}
                rows.append(f"{t}: {tr['state']} ({tr['streak']} de {TRUST_RUNS} corridas de run_skill OK seguidas"
                            + (f", sin revisar: {', '.join(tr['pending'])}" if tr["pending"] else "")
                            + (f"; última falla: {tr['last_error'].splitlines()[0]}" if tr["state"] == "broken" else "")
                            + f"); simulación: {'verificada' if ok else 'sin verificar'} ({good} de {n} OK)")
        return "\n".join(rows) or "No hay skills en code/ todavía.", {"skills": data}


# ==================================================================== the MCP server
class Server:
    def __init__(self, host, port, workspace=None, call_log=None):
        self.host, self.port = host, port
        self.ws, self.call_log = workspace, call_log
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
        if self.client is None or (self.ws and self.client_resets != self.ws.resets):
            self.client = ServiceClient(self.host, self.port, client="mcp")
            self.client_resets = self.ws.resets if self.ws else 0
            self.log(f"conectado al servicio {self.host}:{self.port} ({self.client.backend}, brazos {self.client.arms})")
        return self.client

    def listing(self):
        try:
            return self.robot().tools()
        except ToolError as e:
            self.log(f"sin servicio todavía ({e.message}); anuncio el catálogo con las dos manos")
            return [t.listing() for t in tool_catalog(("left", "right")).values()]

    # ------------------------------------------------------------ requests
    def respond(self, msg):
        """The JSON-RPC reply to one message, or None for a notification. tools/call blocks until done."""
        method, mid = msg.get("method"), msg.get("id")
        if method == "initialize":
            v = (msg.get("params") or {}).get("protocolVersion") or PROTOCOL_VERSION
            return {"jsonrpc": "2.0", "id": mid, "result": {
                "protocolVersion": v, "capabilities": {"tools": {}},
                "serverInfo": {"name": "g1-robot", "version": "0.2.0"},
                "instructions": INSTRUCTIONS + (WORKSPACE_INSTRUCTIONS if self.ws else "")}}
        if method == "tools/list":
            tools = make_tools(self.listing()) + (self.ws.tools() if self.ws else [])
            return {"jsonrpc": "2.0", "id": mid, "result": {"tools": tools}}
        if method == "tools/call":
            return {"jsonrpc": "2.0", "id": mid, "result": self.call_tool(mid, msg.get("params") or {})}
        if method == "ping":
            return {"jsonrpc": "2.0", "id": mid, "result": {}}
        if method == "notifications/cancelled":
            rid = (msg.get("params") or {}).get("requestId")
            if rid in self.running and self.client is not None:
                self.log(f"llamada {rid} ({self.running[rid]}) cancelada: mando stop al servicio")
                try:
                    self.client.stop()
                except ToolError as e:
                    self.log(f"el stop falló: {e.message}")
            return None
        if mid is not None:
            return {"jsonrpc": "2.0", "id": mid, "error": {"code": -32601, "message": f"método {method} no existe"}}
        return None

    def call_tool(self, mid, params):
        name, args = params.get("name", ""), params.get("arguments") or {}
        t0, err = time.time(), None
        with self.call_lock:
            self.running[mid] = name
            try:
                if self.ws and name in self.ws.names():
                    text, data = self.ws.call(name, args)
                    content = [{"type": "text", "text": text}] + _data_block(text, data)
                else:
                    r = self.robot().call_raw(name, args)
                    content = ([{"type": "text", "text": r.text}] if r.text else []) + _data_block(r.text, r.data) + \
                              [{"type": "image", "data": b, "mimeType": "image/jpeg"} for b in r.images]
                # No structuredContent: with it, Claude Code shows the model only that JSON and the images,
                # and drops the Spanish text. The data goes in the "datos:" text block instead.
                result = {"content": content or [{"type": "text", "text": "ok"}], "isError": False}
            except ToolError as e:
                hint = " Puedes reintentar con otros argumentos." if e.retry else ""
                why = f" ({e.reason})" if e.reason else ""
                err = f"{e.code}{why}"
                result = {"content": [{"type": "text", "text": f"Error {e.code}{why}: {e.message}{hint}"}],
                          "isError": True}
            except Exception as e:      # a bug here must not kill the server
                self.log(f"falla en {name}: {e!r}")
                err = f"internal: {e!r}"
                result = {"content": [{"type": "text", "text": f"Error internal: {e}"}], "isError": True}
            finally:
                self.running.pop(mid, None)
        if self.call_log:
            first = next((c["text"] for c in result["content"] if c["type"] == "text"), "")
            with open(self.call_log, "a") as f:
                f.write(json.dumps(dict(t=round(t0, 2), tool=name, args=args, seconds=round(time.time() - t0, 2),
                                        error=err, text=first[:400]), ensure_ascii=False) + "\n")
        return result

    # ------------------------------------------------------------ transports
    def serve_stdio(self):
        for line in sys.stdin:
            line = line.strip()
            if not line:
                continue
            try:
                msg = json.loads(line)
            except json.JSONDecodeError:
                self.send({"jsonrpc": "2.0", "id": None, "error": {"code": -32700, "message": "JSON inválido"}})
                continue
            if not isinstance(msg, dict):
                continue
            if msg.get("method") == "tools/call":     # long: answer from a thread, keep reading (cancel, ping)
                threading.Thread(target=lambda m=msg: self.send(self.respond(m)), daemon=True).start()
            else:
                reply = self.respond(msg)
                if reply:
                    self.send(reply)

    def serve_http(self, bind, port):
        """MCP streamable HTTP, JSON answers only: POST /mcp, one request per POST, no SSE stream."""
        server = self

        class Handler(BaseHTTPRequestHandler):
            protocol_version = "HTTP/1.1"

            def log_message(self, *a):
                pass

            def _reply(self, code, body=None):
                data = json.dumps(body, ensure_ascii=False).encode() if body is not None else b""
                self.send_response(code)
                if body is not None:
                    self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(data)))
                self.end_headers()
                self.wfile.write(data)

            def do_POST(self):
                if self.path.rstrip("/") != "/mcp":
                    return self._reply(404)
                try:
                    msg = json.loads(self.rfile.read(int(self.headers.get("Content-Length", 0))))
                except ValueError:
                    return self._reply(400, {"jsonrpc": "2.0", "id": None,
                                             "error": {"code": -32700, "message": "JSON inválido"}})
                msgs = msg if isinstance(msg, list) else [msg]
                replies = [r for r in (server.respond(m) for m in msgs if isinstance(m, dict)) if r]
                if not replies:
                    return self._reply(202)
                self._reply(200, replies if isinstance(msg, list) else replies[0])

            def do_GET(self):          # no server-initiated stream
                self._reply(405)

            def do_DELETE(self):       # end of session: nothing to free
                self._reply(200, {})

        httpd = ThreadingHTTPServer((bind, port), Handler)
        httpd.daemon_threads = True
        self.log(f"MCP por HTTP en http://{bind}:{port}/mcp")
        httpd.serve_forever()


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--service", default=f"127.0.0.1:{DEFAULT_PORT}", help="host:puerto de robot_service.py")
    ap.add_argument("--http", help="HOST:PUERTO: MCP por HTTP en vez de stdio")
    ap.add_argument("--workspace", help="carpeta de trabajo del sandbox: arranca su propio servicio sim")
    ap.add_argument("--scene", default="cajon", help="--workspace: escena inicial")
    ap.add_argument("--seed", type=int, default=0, help="--workspace: semilla inicial")
    ap.add_argument("--service-port", type=int, default=55710, help="--workspace: puerto del servicio propio")
    ap.add_argument("--verify-port", type=int, default=55720, help="--workspace: puerto de verify_skill")
    ap.add_argument("--viewer", action="store_true", help="--workspace: visor MuJoCo del servicio propio")
    ap.add_argument("--audit-dir", help="--workspace: carpeta de los registros de auditoría del servicio propio")
    ap.add_argument("--log", help="anota cada llamada de herramienta en este .jsonl")
    a = ap.parse_args()
    ws = None
    if a.workspace:
        ws = Workspace(a.workspace, a.scene, a.seed, a.service_port, a.verify_port, a.viewer, a.audit_dir,
                       lambda s: print(f"[robot_mcp] {s}", file=sys.stderr, flush=True))
        host, port = "127.0.0.1", a.service_port
    else:
        host, port = a.service.rsplit(":", 1)
    server = Server(host, int(port), workspace=ws, call_log=a.log)
    signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt))   # stop like Ctrl+C
    try:
        if a.http:
            bind, hport = a.http.rsplit(":", 1)
            server.serve_http(bind, int(hport))
        else:
            server.serve_stdio()
    except KeyboardInterrupt:
        pass
    finally:
        if ws:
            ws.close()


if __name__ == "__main__":
    main()
