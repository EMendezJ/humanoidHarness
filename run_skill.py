"""Run and verify compiled skills: code/<task>/controller.py, plain Python that calls only service tools.

A controller defines

    def main(ctx, **args) -> dict          # the task; raise SkillFailed (or any error) when it fails
    def check(before, after, result)       # optional, sim only: True when the task really happened

`ctx.call(tool, **args)` calls a high- or low-level service tool and returns its ToolResult (`.text`, `.data`,
`.images`); a refusal raises ToolError with `.code` and `.reason`. `ctx.objects(text)` is `find_objects` data.
`check` gets the simulator's ground truth (`sim_objects`, name -> [x, y, z]) from before and after main, and
main's result. Every run is appended to code/<task>/runs.jsonl. A skill is verified when 2 unattended runs of
its current controller.py (same sha256) succeeded.

    python run_skill.py code/pick_can                           # once, against the service on 127.0.0.1:55620
    python run_skill.py code/pick_can --verify --scenes lata_vaso,lata_caja --seeds 2 --depth-shift 8
    python run_skill.py --status                                # every skill and whether it is verified
"""
import argparse
import datetime
import glob
import hashlib
import importlib.util
import json
import os
import sys
import time
import traceback

from robot_service import ToolError, DEFAULT_PORT
from service_client import ServiceClient, LocalService

HERE = os.path.dirname(os.path.abspath(__file__))
VERIFY_RUNS = 2


class SkillFailed(Exception):
    """A controller raises this when the task did not work, with the reason in Spanish or English."""


class Ctx:
    """What a controller gets: the service tools (no internal ones), its arguments and a log."""

    def __init__(self, client, args=None, log=print):
        self.client, self.args, self._log = client, dict(args or {}), log
        self.levels = {t["name"]: t["level"] for t in client.tools()}
        self.calls = 0

    def call(self, tool, **args):
        if self.levels.get(tool) not in ("high", "low"):
            raise SkillFailed(f"'{tool}' no es una herramienta del servicio para controladores")
        self.calls += 1
        r = self.client.call(tool, args)
        self._log(f"  {tool}({json.dumps(args, ensure_ascii=False)}) -> {r.text[:160]}")
        return r

    def objects(self, text=""):
        """find_objects: [{id, pixel, position, height_m, width_m, color, match, reachable, ...}]."""
        return self.call("find_objects", text=text).data["objects"]

    def log(self, msg):
        self._log(f"  {msg}")


def load(task_dir):
    path = os.path.join(task_dir, "controller.py")
    spec = importlib.util.spec_from_file_location(f"controller_{os.path.basename(task_dir.rstrip('/'))}", path)
    mod = importlib.util.module_from_spec(spec)
    sys.modules["run_skill"] = sys.modules[__name__]      # `from run_skill import SkillFailed` in a controller
    spec.loader.exec_module(mod)
    with open(path, "rb") as f:
        return mod, hashlib.sha256(f.read()).hexdigest()[:16]


def run_once(task_dir, client, args=None, log=print):
    """Run the controller once against a connected service and record it. Returns the run record."""
    mod, sha = load(task_dir)
    info = client.info()
    sim = client.backend == "sim"
    truth = (lambda: client.call("sim_objects").data) if sim else (lambda: None)
    ctx = Ctx(client, args, log)
    rec = dict(t=datetime.datetime.now().isoformat(timespec="seconds"), sha=sha, backend=client.backend,
               sim=info.get("sim"), args=ctx.args, unattended=client.backend in ("sim", "fake"))
    t0 = time.time()
    before = truth()
    try:
        result = mod.main(ctx, **ctx.args)
        rec["result"] = result
        ok, why = True, ""
        if sim and hasattr(mod, "check"):
            ok = bool(mod.check(before, truth(), result))
            why = "" if ok else "check() de la simulación dice que la tarea no ocurrió"
    except ToolError as e:
        ok, why = False, f"{e.code}{'/' + e.reason if getattr(e, 'reason', None) else ''}: {e.message}"
    except Exception as e:      # the controller's own failure or bug: recorded, not raised
        ok, why = False, f"{type(e).__name__}: {e}"
        if not isinstance(e, SkillFailed):
            why += "\n" + traceback.format_exc(limit=3)
    rec.update(ok=ok, error=why or None, seconds=round(time.time() - t0, 1), calls=ctx.calls)
    with open(os.path.join(task_dir, "runs.jsonl"), "a") as f:
        f.write(json.dumps(rec, ensure_ascii=False, default=str) + "\n")
    return rec


def status(task_dir):
    """(verified, successful unattended runs of the current controller, runs of the current controller)."""
    _, sha = load(task_dir)
    runs = []
    path = os.path.join(task_dir, "runs.jsonl")
    if os.path.exists(path):
        with open(path) as f:
            runs = [r for r in map(json.loads, f) if r["sha"] == sha]
    good = sum(r["ok"] and r["unattended"] for r in runs)
    return good >= VERIFY_RUNS, good, len(runs)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("task", nargs="?", help="carpeta de la skill, p. ej. code/pick_can")
    ap.add_argument("--arg", action="append", default=[], help="argumento de main(): nombre=valor (JSON o texto)")
    ap.add_argument("--service", default=f"127.0.0.1:{DEFAULT_PORT}", help="servicio ya corriendo (sin --verify)")
    ap.add_argument("--verify", action="store_true", help="arranca un servicio sim propio por corrida")
    ap.add_argument("--scenes", default="lata_vaso", help="--verify: escenas separadas por comas")
    ap.add_argument("--seeds", type=int, default=VERIFY_RUNS, help="--verify: semillas por escena")
    ap.add_argument("--depth-shift", type=int, default=8,
                    help="--verify: error depth->color en px; 8 (~1 cm) por defecto, como el robot real calibrado")
    ap.add_argument("--seg-host", help="--verify: servidor SAM2")
    ap.add_argument("--port", type=int, default=55650, help="--verify: puerto del servicio propio")
    ap.add_argument("--status", action="store_true", help="lista las skills de code/ y si están verificadas")
    ap.add_argument("--record", action="store_true", help="anota tiempo y resultado en docs/measurements.csv")
    a = ap.parse_args()
    if a.status or not a.task:
        for d in sorted(glob.glob(os.path.join(HERE, "code", "*", "controller.py"))):
            d = os.path.dirname(d)
            ok, good, n = status(d)
            print(f"{os.path.relpath(d, HERE):30s} {'verificada' if ok else 'sin verificar'} "
                  f"({good} de {n} corridas sin operador OK con el controller.py actual)")
        return
    args = {}
    for kv in a.arg:
        k, _, v = kv.partition("=")
        try:
            args[k] = json.loads(v)
        except ValueError:
            args[k] = v
    if not os.path.exists(os.path.join(a.task, "controller.py")):
        ap.error(f"no existe {a.task}/controller.py")
    results = []
    if a.verify:
        extra = ["--depth-shift", str(a.depth_shift)] + (["--seg-host", a.seg_host] if a.seg_host else [])
        for scene in a.scenes.split(","):
            for seed in range(a.seeds):
                svc = LocalService(a.port, "sim", scene, seed, 0.5, extra=extra)
                try:
                    print(f"== {scene} semilla {seed} depth_shift {a.depth_shift}", flush=True)
                    results.append(run_once(a.task, svc.client, args))
                finally:
                    svc.close()
    else:
        host, port = a.service.split(":")
        results.append(run_once(a.task, ServiceClient(host, int(port), client="skill"), args))
    for r in results:
        print(f"{'OK ' if r['ok'] else 'FAIL'} {r['sim'] or r['backend']} {r['seconds']} s, {r['calls']} llamadas"
              + (f": {r['error']}" if r["error"] else ""))
    if a.record:
        from measurements import append
        secs = sorted(r["seconds"] for r in results)
        append(experiment=f"Compiled skill {os.path.basename(a.task.rstrip('/'))} (no AI)", component="run_skill.py",
               backend=results[0]["backend"], model="none", runs=len(results), ok=sum(r["ok"] for r in results),
               median_s=secs[len(secs) // 2], max_s=secs[-1], cost_usd=0.0,
               command="run_skill.py " + " ".join(sys.argv[1:]),
               notes=f"{sum(r['calls'] for r in results) / len(results):.1f} tool calls per run"
                     + (f"; {a.depth_shift} px depth error" if a.verify else ""))
    ok, good, n = status(a.task)
    print(f"\n{a.task}: {'verificada' if ok else 'sin verificar'} ({good} de {n} corridas sin operador OK "
          f"con el controller.py actual)")
    sys.exit(0 if all(r["ok"] for r in results) else 1)


if __name__ == "__main__":
    main()
