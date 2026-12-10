"""Client for robot_service.py. Same call() as robot_service.ToolHost, so an agent uses either.

    from service_client import ServiceClient
    robot = ServiceClient("127.0.0.1", 55620, client="agent")
    r = robot.call("look")          # ToolResult: r.text, r.data, r.images
"""
import base64
import json
import os
import signal
import subprocess
import sys
import tempfile
import time

import cv2
import numpy as np
import zmq

from robot_service import ToolError, ToolResult, DEFAULT_PORT


class ServiceClient:
    def __init__(self, host="127.0.0.1", port=DEFAULT_PORT, client="agent", control_timeout_ms=3000):
        self.host, self.port, self.client = host, port, client
        self.ctx = zmq.Context.instance()
        self.control_timeout_ms = control_timeout_ms
        self.sock = None
        self._connect()
        info = self.info()
        self.arms, self.backend = tuple(info["arms"]), info["backend"]
        self.pid = info.get("pid")      # a new pid means the service restarted and lost the call in progress

    def _connect(self):
        if self.sock is not None:
            self.sock.close(linger=0)
        self.sock = self.ctx.socket(zmq.REQ)
        self.sock.setsockopt(zmq.LINGER, 0)
        self.sock.connect(f"tcp://{self.host}:{self.port}")

    def _control(self, req):
        s = self.ctx.socket(zmq.REQ)
        s.setsockopt(zmq.LINGER, 0)
        s.setsockopt(zmq.RCVTIMEO, self.control_timeout_ms)
        s.connect(f"tcp://{self.host}:{self.port + 1}")
        try:
            s.send_json({**req, "client": self.client})
            return s.recv_json()
        except zmq.Again:
            raise ToolError("unavailable", f"el servicio del robot no responde en {self.host}:{self.port + 1}")
        finally:
            s.close()

    def info(self):
        return self._control({"op": "info"})

    def stop(self):
        return self._control({"op": "stop"})

    def tools(self):
        """The service's tool catalog, as robot_service.ToolHost.tools() gives it."""
        return self._control({"op": "tools"})["tools"]

    def call(self, name, args=None, timeout_s=None):
        """Returns a ToolResult with the images as RGB arrays. Raises ToolError. Ctrl+C during the call
        sends a stop and waits up to 10 s for the service to report where the motion ended."""
        r = self.call_raw(name, args, timeout_s)
        return r._replace(images=[self._decode(b) for b in r.images])

    def call_raw(self, name, args=None, timeout_s=None):
        """Same as call(), with the images as the service sent them (base64 JPEG)."""
        self.pid = self.info().get("pid")   # the service this call goes to; raises unavailable when it is down
        self.sock.send_json({"tool": name, "args": args or {}, "client": self.client})
        try:
            reply = self._recv(timeout_s)
        except KeyboardInterrupt:
            self.stop()
            try:
                reply = self._recv(10.0)
            except ToolError:
                raise ToolError("stopped", "el operador detuvo el movimiento; el servicio no confirmó dónde "
                                           "quedaron los brazos")
        if not reply.get("ok"):
            e = reply.get("error") or {}
            raise ToolError(e.get("code", "internal"), e.get("message", "error sin mensaje"), e.get("retry", False),
                            e.get("reason"))
        return ToolResult(reply.get("text", ""), reply.get("data") or {}, reply.get("images", []))

    HEARTBEAT_S = 2.0   # while a call runs, ask the control port this often whether the service is alive
    HEARTBEAT_MISSES = 3  # control answers missed in a row before the service counts as gone

    def _recv(self, timeout_s):
        waited, next_beat, misses = 0.0, self.HEARTBEAT_S, 0
        while not self.sock.poll(200):   # short polls, so Ctrl+C reaches the caller at once
            waited += 0.2
            if timeout_s is not None and waited >= timeout_s:
                self._connect()          # a REQ socket that missed its reply cannot send again
                raise ToolError("unavailable", f"el servicio del robot no respondió en {timeout_s:.0f} s")
            if waited >= next_beat:
                next_beat = waited + self.HEARTBEAT_S
                gone = self._gone()
                misses = misses + 1 if gone == "silent" else 0
                if gone == "restarted" or misses >= self.HEARTBEAT_MISSES:
                    self._connect()
                    why = ("se reinició" if gone == "restarted" else
                           f"dejó de responder (sin respuesta en {misses} revisiones seguidas)")
                    raise ToolError("unavailable", f"el servicio del robot {why} durante la llamada: la llamada se "
                                                   f"perdió. No sabes dónde quedaron los brazos. Espera "
                                                   f"instrucciones de la persona.")
        return json.loads(self.sock.recv())

    def _gone(self):
        """None while the same service answers on the control port; "silent" when it does not answer;
        "restarted" when another process answers."""
        try:
            pid = self.info().get("pid")
        except ToolError:
            return "silent"
        return "restarted" if self.pid is not None and pid != self.pid else None

    @staticmethod
    def _decode(b64):
        buf = np.frombuffer(base64.standard_b64decode(b64), np.uint8)
        return cv2.imdecode(buf, cv2.IMREAD_COLOR)[:, :, ::-1].copy()

    def close(self):
        self.sock.close(linger=0)


HERE = os.path.dirname(os.path.abspath(__file__))


class LocalService:
    """robot_service.py in a child process (sim or fake, unattended), armed through its operator folder.
    For tests and skill verification. self.client is a connected ServiceClient."""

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
