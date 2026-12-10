"""The skill library: compiled skills in code/<task>/, how they run, and how far each one is trusted.

A skill is code/<task>/ with TASK.md (first lines "Goal: ..." and "Arguments: ..."), controller.py and the
runs.jsonl log. A skill is a cache of a solved method (docs/adr/0006): its trust state comes from the run log
of the current controller.py, never from the simulator:

    new       just compiled or repaired: the agent watches each step
    trusted   2 successful unassisted runs in a row, each confirmed by the agent's final check
    broken    the last run failed, by the skill's own checks or by the agent's final check

`run_skill.py` is the command line; the robot service's `run_skill` and `confirm_run` tools run skills for
agents and record the agent's final check. `status()` and `verified_skills()` are the older sim verification
(2 runs OK, judged with the simulator's check()), kept for the benchmark. This module does not import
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
import uuid

HERE = os.path.dirname(os.path.abspath(__file__))
SKILLS_DIR = os.path.join(HERE, "code")
VERIFY_RUNS = 2
TRUST_RUNS = 2    # successful unassisted runs in a row, confirmed by the agent, that make a skill trusted
TRUST_SOURCES = ("agent", "cli")    # runs that count for trust: not the sim verification, which uses check()
LIVE = False      # True when the skill set changes while the service runs (robot_service --skills-dir)


class SkillFailed(Exception):
    """A controller raises this when the task did not work, with the reason in Spanish or English."""


class Ctx:
    """What a controller gets: the service tools (no internal ones), its arguments and a log."""

    def __init__(self, client, args=None, log=print):
        self.client, self.args, self._log = client, dict(args or {}), log
        self.levels = {t["name"]: t["level"] for t in client.tools()}
        self.calls = 0
        self.steps = []     # [{step, ok, measured, why}], from step()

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

    def step(self, name, ok, measured=None, why=""):
        """Record one step's own check: {ok, measured, why}, from what the step measured with tools. A step
        that is already done at the start reports ok with why "ya estaba hecho". Raises SkillFailed when not ok."""
        self.steps.append({"step": name, "ok": bool(ok), "measured": measured, "why": why})
        self._log(f"  paso {name}: {'OK' if ok else 'FALLÓ'} {json.dumps(measured, ensure_ascii=False, default=str)}"
                  f"{' ' + why if why else ''}")
        if not ok:
            raise SkillFailed(f"paso {name}: {why or 'su revisión falló'}")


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


def run_once(task_dir, client, args=None, log=print, record=True, source="verify"):
    """Run the controller once and record it in runs.jsonl. client: a ServiceClient, or anything with the same
    tools(), info(), call(name, args) and backend. record=False: tests, not appended to runs.jsonl. source:
    "agent" (the run_skill tool), "cli" (run_skill.py on a running service) or "verify" (sim verification).
    Returns (record, the exception that ended the run or None).

    The record keeps two results apart: skill_ok (main() finished and every ctx.step() passed) and truth_ok
    (the sim's check(), None without one). ok is both, as the sim verification counts it. Trust uses skill_ok
    and the agent's confirmed, never truth_ok."""
    from robot_service import ToolError
    mod, sha = load(task_dir)
    exc = None
    info = client.info()
    sim = client.backend == "sim"
    truth = (lambda: client.call("sim_objects").data) if sim else (lambda: None)
    ctx = Ctx(client, args, log)
    name = os.path.basename(task_dir.rstrip("/"))
    rec = dict(run_id=f"{name}.{uuid.uuid4().hex[:6]}", t=datetime.datetime.now().isoformat(timespec="seconds"),
               sha=sha, source=source, backend=client.backend, sim=info.get("sim"), args=ctx.args,
               unattended=client.backend in ("sim", "fake"))
    t0 = time.time()
    before = truth()
    truth_ok = None
    try:
        result = mod.main(ctx, **ctx.args)
        rec["result"] = result
        ok, why = True, ""
        if sim and hasattr(mod, "check"):
            truth_ok = bool(mod.check(before, truth(), result))
    except ToolError as e:
        exc = e
        ok, why = False, f"{e.code}{'/' + e.reason if getattr(e, 'reason', None) else ''}: {e.message}"
    except Exception as e:      # the controller's own failure or bug: recorded, not raised
        exc = e
        ok, why = False, f"{type(e).__name__}: {e}"
        if not isinstance(e, SkillFailed):
            why += "\n" + traceback.format_exc(limit=3)
    rec["interrupted"] = getattr(exc, "code", None) in ("stopped", "disarmed")   # the operator, not the skill
    rec.update(skill_ok=ok, truth_ok=truth_ok, ok=ok and truth_ok is not False,
               error=why or (None if truth_ok is not False else "check() de la simulación dice que la tarea no "
                                                                 "ocurrió"),
               seconds=round(time.time() - t0, 1), calls=ctx.calls, steps=ctx.steps, confirmed=None,
               assisted=False)
    if record:
        with open(os.path.join(task_dir, "runs.jsonl"), "a") as f:
            f.write(json.dumps(rec, ensure_ascii=False, default=str) + "\n")
    return rec, exc


def _runs(task_dir):
    path = os.path.join(task_dir, "runs.jsonl")
    if not os.path.exists(path):
        return []
    with open(path) as f:
        return [json.loads(l) for l in f if l.strip()]


def trust(task_dir):
    """{state, streak, runs, pending, last_error}: the trust state of the current controller.py, from the runs
    of TRUST_SOURCES. A run fails when the skill's own checks failed or the agent's final check said no; it
    counts toward trusted when the skill said OK, the agent confirmed it and nobody helped (ask_operator). An
    assisted run, or a run that the operator stopped, breaks the row without making the skill broken. A run the agent has not checked yet (pending) changes nothing."""
    sha = sha_of(task_dir)
    runs = [r for r in _runs(task_dir) if r.get("sha") == sha and r.get("source") in TRUST_SOURCES]
    streak, last, last_error, pending = 0, None, None, []
    for r in runs:
        if r.get("interrupted"):            # an operator stop says nothing about the skill, but breaks the row
            streak, last = 0, "interrupted"
        elif not r.get("skill_ok") or r.get("confirmed") is False:
            streak, last = 0, "fail"
            last_error = r.get("error") or f"la revisión final dice que no: {r.get('confirm_why') or ''}".strip()
        elif r.get("confirmed") and not r.get("assisted"):
            streak, last = streak + 1, "good"
        elif r.get("confirmed"):
            streak, last = 0, "assisted"
        else:
            pending.append(r["run_id"])
    state = "broken" if last == "fail" else "trusted" if streak >= TRUST_RUNS else "new"
    return {"state": state, "streak": streak, "runs": len(runs), "pending": pending, "last_error": last_error}


def find_run(run_id):
    """(task_dir, record) of a run_id "<skill>.<hex>" in SKILLS_DIR; (None, None) when it does not exist."""
    name = run_id.split(".")[0]
    d = os.path.join(SKILLS_DIR, name)
    if not name or not os.path.isdir(d):
        return None, None
    for r in _runs(d):
        if r.get("run_id") == run_id:
            return d, r
    return d, None


def confirm(task_dir, run_id, success, why="", assisted=False):
    """Write the agent's final check into the run's record. Returns the updated record."""
    runs, out = _runs(task_dir), None
    for r in runs:
        if r.get("run_id") == run_id:
            r.update(confirmed=bool(success), confirm_why=why, assisted=bool(assisted or r.get("assisted")))
            out = r
    if out is None:
        raise KeyError(run_id)
    tmp = os.path.join(task_dir, "runs.jsonl.tmp")
    with open(tmp, "w") as f:
        for r in runs:
            f.write(json.dumps(r, ensure_ascii=False, default=str) + "\n")
    os.replace(tmp, os.path.join(task_dir, "runs.jsonl"))
    return out


def all_skills():
    """{name: task_dir} of every skill in SKILLS_DIR (code/<task>/controller.py), whatever its trust state."""
    return {os.path.basename(os.path.dirname(p)): os.path.dirname(p)
            for p in sorted(glob.glob(os.path.join(SKILLS_DIR, "*", "controller.py")))}


def status(task_dir):
    """Sim verification, for the benchmark: (verified, successful unattended runs of the current controller,
    runs of the current controller), counting only verification runs (judged with the sim's check())."""
    sha = sha_of(task_dir)
    runs = []
    path = os.path.join(task_dir, "runs.jsonl")
    if os.path.exists(path):
        with open(path) as f:
            runs = [r for r in map(json.loads, f) if r["sha"] == sha and r.get("source", "verify") == "verify"]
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
