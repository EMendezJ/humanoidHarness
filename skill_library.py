"""The skill library: compiled skills in code/<task>/, how they run, and which are verified.

A skill is code/<task>/ with TASK.md (first lines "Goal: ..." and "Arguments: ..."), controller.py and the
runs.jsonl log. Verified: 2 successful unattended runs of the current controller.py. `run_skill.py` is the
command line; the robot service's `run_skill` tool runs verified skills for agents. This module does not import
robot_service at load time, so the service can import it.
"""
import datetime
import glob
import hashlib
import importlib.util
import json
import os
import time
import traceback

HERE = os.path.dirname(os.path.abspath(__file__))
SKILLS_DIR = os.path.join(HERE, "code")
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
    spec.loader.exec_module(mod)
    return mod, sha_of(task_dir)


def sha_of(task_dir):
    """Short sha256 of controller.py: a run counts toward verification only for the same file."""
    with open(os.path.join(task_dir, "controller.py"), "rb") as f:
        return hashlib.sha256(f.read()).hexdigest()[:16]


def run_once(task_dir, client, args=None, log=print, record=True):
    """Run the controller once and record it in runs.jsonl. client: a ServiceClient, or anything with the same
    tools(), info(), call(name, args) and backend. record=False: tests, not appended to runs.jsonl. Returns (record, the exception that ended the run or None)."""
    from robot_service import ToolError
    mod, sha = load(task_dir)
    exc = None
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
        exc = e
        ok, why = False, f"{e.code}{'/' + e.reason if getattr(e, 'reason', None) else ''}: {e.message}"
    except Exception as e:      # the controller's own failure or bug: recorded, not raised
        exc = e
        ok, why = False, f"{type(e).__name__}: {e}"
        if not isinstance(e, SkillFailed):
            why += "\n" + traceback.format_exc(limit=3)
    rec.update(ok=ok, error=why or None, seconds=round(time.time() - t0, 1), calls=ctx.calls)
    if record:
        with open(os.path.join(task_dir, "runs.jsonl"), "a") as f:
            f.write(json.dumps(rec, ensure_ascii=False, default=str) + "\n")
    return rec, exc


def status(task_dir):
    """(verified, successful unattended runs of the current controller, runs of the current controller)."""
    sha = sha_of(task_dir)
    runs = []
    path = os.path.join(task_dir, "runs.jsonl")
    if os.path.exists(path):
        with open(path) as f:
            runs = [r for r in map(json.loads, f) if r["sha"] == sha]
    good = sum(r["ok"] and r["unattended"] for r in runs)
    return good >= VERIFY_RUNS, good, len(runs)


def verified_skills():
    """{name: task_dir} of every verified skill in code/."""
    out = {}
    for path in sorted(glob.glob(os.path.join(SKILLS_DIR, "*", "controller.py"))):
        d = os.path.dirname(path)
        if status(d)[0]:
            out[os.path.basename(d)] = d
    return out


def describe(task_dir):
    """The "Goal:" and "Arguments:" lines of TASK.md, joined; the folder name when they are missing."""
    path = os.path.join(task_dir, "TASK.md")
    lines = open(path).read().splitlines() if os.path.exists(path) else []
    keep = [l.strip() for l in lines if l.startswith(("Goal:", "Arguments"))]
    return " ".join(keep) or os.path.basename(task_dir)
