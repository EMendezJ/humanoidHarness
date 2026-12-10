"""Skill benchmark: an agent compiles a skill inside a sandbox, then hidden seeds test it. See docs/BENCHMARK.md.

Runs on the host (it starts containers). Each trial:
  1. copies the model's library bench/<harness>/<model>/ to runs/bench/<harness>/<model>/<task>/<time>/work,
  2. starts robot_mcp.py in vanttec-dev with that work folder and its own sim service (MCP over HTTP),
  3. runs the agent in its sandbox container, which mounts only the work folder,
  4. verifies the skill again with seeds the agent never saw (100+),
  5. writes result.json, adds a row to docs/measurements.csv, and copies a passing skill into the library.

    python3 bench.py run --harness claude-code --model fable --task open_drawer
    python3 bench.py run --harness claude-code --model opus --task close_drawer --viewer
    python3 bench.py report
"""
import argparse
import datetime
import glob
import hashlib
import json
import os
import shutil
import statistics
import subprocess
import sys
import time
import urllib.request

HERE = os.path.dirname(os.path.abspath(__file__))
VANTTEC = os.path.dirname(os.path.dirname(HERE))           # ~/Projects/vanttec, /vanttec in the containers
DEV_IMAGE, DEV_CONTAINER = "vanttec-dev:latest", "vanttec-dev"
NETWORK = "hh-bench"         # private network: the sandbox reaches the robot container, nothing else of ours
MCP_PORT = 8000
HIDDEN_SEED, HIDDEN_RUNS = 100, 3
# Environment copied from vanttec-dev into the robot container. Only these names: no API key ever crosses.
ROBOT_ENV = ("PYTHONPATH", "FABLE_PICK_BRAINCO", "FABLE_PICK_MJCF", "FABLE_PICK_URDF", "NVIDIA_DRIVER_CAPABILITIES",
             "NVIDIA_VISIBLE_DEVICES", "__GLX_VENDOR_LIBRARY_NAME", "__NV_PRIME_RENDER_OFFLOAD")
# Parts of the repo hidden from the robot container, where the agent's controller code runs.
MASKED_DIRS = ("runs", "bench", "docs", "code", "memory", "sandbox")
MASKED_FILES = ("selftest_drawer.py", "CLAUDE.md", "README.md", "GLOSSARY.md")

TASKS = {
    "open_drawer": dict(scene="cajon", prompt=(
        "Enséñale al robot a abrir el cajón del mueble que está sobre la mesa, jalándolo de su jaladera, y "
        "compílalo como la skill open_drawer. Al final el cajón queda abierto al menos 17 cm, para que quepan "
        "vasos adentro, y las dos manos quedan libres. La escena de la tarea es cajon. Sigue AGENTS.md.")),
    "close_drawer": dict(scene="cajon_abierto", prompt=(
        "Enséñale al robot a cerrar el cajón abierto del mueble que está sobre la mesa, empujándolo con su "
        "jaladera, y compílalo como la skill close_drawer. Al final el cajón queda cerrado (abierto menos de "
        "2 cm) y las dos manos quedan libres. La escena de la tarea es cajon_abierto. Sigue AGENTS.md.")),
    # A whole task, not a skill: the agent decides what to compile (AGENTS.md, "Do a task").
    "store_cups": dict(scene="cajon", kind="task", prompt=(
        "Guarda los dos vasos que están sobre la mesa dentro del cajón del mueble. Al final el cajón queda "
        "cerrado y las dos manos quedan libres. La escena es cajon. Sigue AGENTS.md.")),
}
SKILL_SCENES = {"open_drawer": "cajon", "close_drawer": "cajon_abierto"}   # start scene of each skill, hidden seeds


def skill_scene(task_dir, default="cajon"):
    """The scene a skill starts from: the one its own verification ran on most, else SKILL_SCENES, else default."""
    try:
        scenes = [json.loads(l)["sim"]["scene"] for l in open(os.path.join(task_dir, "runs.jsonl"))]
    except (OSError, KeyError, TypeError, ValueError):
        scenes = []
    if scenes:
        return max(set(scenes), key=scenes.count)
    return SKILL_SCENES.get(os.path.basename(task_dir.rstrip("/")), default)


def task_check(truth, hands):
    """store_cups: (ok, why) from the simulator's truth at the end of the agent's run."""
    closed = truth["cajon_abierto_m"][0]
    front, mid = truth["jaladera"][0] + 0.033, truth["jaladera"][1]       # handle bar 3.3 cm before the front
    inside = {n: front < truth[n][0] < front + 0.20 and abs(truth[n][1] - mid) < 0.14 and truth[n][2] > 0.06
              for n in ("vaso_rojo", "vaso_azul")}
    held = [s for s, v in hands.items() if v.get("held")]
    why = f"cajón abierto {closed * 100:.1f} cm; dentro: {inside}; manos ocupadas: {held or 'ninguna'}"
    return closed < 0.02 and all(inside.values()) and not held, why

HARNESSES = {
    "claude-code": dict(image="hh-sandbox-claude-code:2.1.337", env=".env.claude-code", run="run_claude_code",
                        models={"opus": "claude-opus-5-5", "fable": "claude-fable-5-2"}),
    "freehand": dict(image="hh-sandbox-freehand:0.1.5", env=".env.freehand", run="run_freehand",
                     models={"opus": "claude-opus-5-5", "fable": "claude-fable-5-2",
                             "astra": "gpt-6.2-astra", "sol": "gpt-6.2-sol"}),
}


def in_box(path):
    """A host path under ~/Projects/vanttec as the containers see it (/vanttec/...)."""
    return "/vanttec/" + os.path.relpath(os.path.abspath(path), VANTTEC)


def robot_env():
    env = subprocess.run(["docker", "inspect", DEV_CONTAINER, "--format", "{{json .Config.Env}}"],
                         capture_output=True, text=True, check=True).stdout
    keep = [kv for kv in json.loads(env) if kv.split("=", 1)[0] in ROBOT_ENV]
    return [x for kv in keep for x in ("-e", kv)]


def start_robot(name, trial, work, scene, viewer):
    """The robot side of a trial: robot_mcp.py and its sim services in a container of the dev image, with the
    repo read-only (tests and docs masked), the trial folder writable, and no credentials."""
    hh = in_box(HERE)
    mounts = ["-v", f"{HERE}:{hh}:ro", "-v", f"{trial}:{in_box(trial)}"]
    for d in ("xr_teleoperate/assets", "G1-Playground"):
        mounts += ["-v", f"{VANTTEC}/humanoide/{d}:/vanttec/humanoide/{d}:ro"]
    for d in MASKED_DIRS:
        mounts += ["--tmpfs", f"{hh}/{d}"]
    for f in MASKED_FILES:
        mounts += ["-v", f"/dev/null:{hh}/{f}:ro"]
    if viewer:
        mounts += ["-v", "/tmp/.X11-unix:/tmp/.X11-unix", "-e", f"DISPLAY={os.environ.get('DISPLAY', ':0')}"]
    mcp = (f"python robot_mcp.py --workspace {in_box(work)} --scene {scene} --seed 0 --http 0.0.0.0:{MCP_PORT} "
           f"--log {in_box(trial)}/mcp_calls.jsonl --audit-dir {in_box(trial)}/audit" + (" --viewer" if viewer else ""))
    boot = ("source /opt/ros/humble/setup.bash >/dev/null 2>&1; source /opt/humanoid/venv/bin/activate; "
            f"cd {hh}; exec {mcp} > {in_box(trial)}/mcp.log 2>&1")
    subprocess.run(["docker", "run", "-d", "--rm", "--name", name, "--network", NETWORK, "--gpus", "all",
                    "--user", f"{os.getuid()}:{os.getgid()}", "-e", "HOME=/tmp", "-e", "MUJOCO_GL=egl",
                    "-e", f"HH_RUNS_DIR={in_box(trial)}/audit", *robot_env(), *mounts,
                    DEV_IMAGE, "bash", "-lc", boot], check=True, capture_output=True)


def robot_exec(name, cmd, capture=False):
    boot = ("source /opt/ros/humble/setup.bash >/dev/null 2>&1; source /opt/humanoid/venv/bin/activate; "
            f"cd {in_box(HERE)}; {cmd}")
    return subprocess.run(["docker", "exec", name, "bash", "-lc", boot], text=True, capture_output=capture)


def final_state(name):
    """(sim truth, hands) of the agent's live scene, read inside the robot container."""
    py = ("import json; from service_client import ServiceClient; c = ServiceClient('127.0.0.1', 55710, "
          "client='bench'); print(json.dumps([c.call('sim_objects').data, c.call('status').data['hands']]))")
    out = robot_exec(name, f"python -c \"{py}\" 2>/dev/null", capture=True).stdout.strip().splitlines()
    return json.loads(out[-1])


EGRESS_ALLOW = "api.anthropic.com,api.openai.com"


def ensure_network():
    """hh-bench, internal: no route out. Recreated when an older one is not internal."""
    r = subprocess.run(["docker", "network", "inspect", NETWORK, "--format", "{{.Internal}}"],
                       capture_output=True, text=True)
    if r.returncode == 0 and r.stdout.strip() == "true":
        return
    if r.returncode == 0:
        subprocess.run(["docker", "network", "rm", NETWORK], check=True, capture_output=True)
    subprocess.run(["docker", "network", "create", "--internal", NETWORK], check=True, capture_output=True)


def start_egress(name):
    """The only way out of hh-bench: an HTTPS proxy to the model APIs (sandbox/egress_proxy.py)."""
    subprocess.run(["docker", "run", "-d", "--rm", "--name", name, "--entrypoint", "python",
                    "-v", f"{HERE}/sandbox/egress_proxy.py:/egress_proxy.py:ro", HARNESSES["freehand"]["image"],
                    "/egress_proxy.py", "--allow", EGRESS_ALLOW], check=True, capture_output=True)
    subprocess.run(["docker", "network", "connect", NETWORK, name], check=True, capture_output=True)


def proxy_env(egress, robot):
    url = f"http://{egress}:3128"
    return ["-e", f"HTTPS_PROXY={url}", "-e", f"https_proxy={url}", "-e", f"HTTP_PROXY={url}",
            "-e", f"http_proxy={url}", "-e", f"NO_PROXY={robot}", "-e", f"no_proxy={robot}"]


def container_ip(name):
    return subprocess.run(["docker", "inspect", name, "--format",
                           "{{(index .NetworkSettings.Networks \"" + NETWORK + "\").IPAddress}}"],
                          capture_output=True, text=True).stdout.strip()


def library(harness, model):
    """bench/<harness>/<model>/: the skills this model compiled, plus the sandbox guide."""
    d = os.path.join(HERE, "bench", harness, model)
    for sub in ("code", "memory"):
        os.makedirs(os.path.join(d, sub), exist_ok=True)
    shutil.copy(os.path.join(HERE, "sandbox", "AGENTS.md"), os.path.join(d, "AGENTS.md"))
    with open(os.path.join(d, "CLAUDE.md"), "w") as f:
        f.write("@AGENTS.md\n")
    return d


def mcp_ready(url, timeout):
    body = json.dumps({"jsonrpc": "2.0", "id": 0, "method": "ping"}).encode()
    t0 = time.time()
    while time.time() - t0 < timeout:
        try:
            req = urllib.request.Request(url, body, {"Content-Type": "application/json"})
            urllib.request.urlopen(req, timeout=2).read()
            return True
        except OSError:
            time.sleep(1)
    return False


def skill_status(task_dir):
    """(verified, ok runs, runs) of the current controller.py, as skill_library.status counts them."""
    path = os.path.join(task_dir, "controller.py")
    if not os.path.exists(path):
        return False, 0, 0
    sha = hashlib.sha256(open(path, "rb").read()).hexdigest()[:16]
    runs = []
    log = os.path.join(task_dir, "runs.jsonl")
    if os.path.exists(log):
        runs = [r for r in map(json.loads, open(log)) if r["sha"] == sha]
    good = sum(r["ok"] and r["unattended"] for r in runs)
    return good >= 2, good, len(runs)


def claude_result(transcript):
    """cost, turns, seconds and the final text of a Claude Code stream-json run."""
    out = dict(cost_usd=None, turns=None, agent_s=None, final=None, tool_calls=0)
    if not os.path.exists(transcript):
        return out
    for line in open(transcript):
        try:
            d = json.loads(line)
        except ValueError:
            continue
        if d.get("type") == "assistant":
            out["tool_calls"] += sum(c.get("type") == "tool_use" for c in d["message"].get("content", []))
        if d.get("type") == "result":
            out.update(cost_usd=d.get("total_cost_usd"), turns=d.get("num_turns"),
                       agent_s=round(d.get("duration_ms", 0) / 1000, 1), final=d.get("result"),
                       stop=d.get("subtype"))
    return out


def new_trial(harness, model, task):
    lib = library(harness, model)
    stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    trial = os.path.join(HERE, "runs", "bench", harness, model, task, stamp)
    work = os.path.join(trial, "work")
    shutil.copytree(lib, work)
    os.makedirs(os.path.join(trial, "audit"))
    return lib, trial, work, stamp


def wait_robot(name, trial):
    url = f"http://{container_ip(name)}:{MCP_PORT}/mcp"
    if not mcp_ready(url, 180):
        sys.exit(f"el servidor MCP no respondió; ver {os.path.relpath(trial, HERE)}/mcp.log")
    return f"http://{name}:{MCP_PORT}/mcp"          # the address the sandbox uses, on the private network


def stop(name):
    subprocess.run(["docker", "stop", "-t", "20", name], capture_output=True)


def run_claude_code(a, h, model_id, task, url, trial, work, stamp):
    env_file = os.path.join(HERE, "sandbox", h["env"])
    mcp_config = json.dumps({"mcpServers": {"g1": {"type": "http", "url": url}}})
    name = f"hh-agent-{stamp}"
    cmd = ["docker", "run", "--rm", "--name", name, "--network", NETWORK, "-v", f"{work}:/work",
           "--env-file", env_file, *a.net_env, "--user", f"{os.getuid()}:{os.getgid()}", "-e", "HOME=/tmp/home",
           "--memory", "4g", "--pids-limit", "512", h["image"],
           "-p", task["prompt"], "--model", model_id, "--mcp-config", mcp_config, "--strict-mcp-config",
           "--allowedTools", "mcp__g1", "Read", "Write", "Edit", "MultiEdit", "Glob", "Grep", "TodoWrite",
           "--disallowedTools", "Bash", "WebFetch", "WebSearch", "Task", "Agent",
           "--max-budget-usd", str(a.budget), "--output-format", "stream-json", "--verbose"]
    print(f"agente claude-code/{model_id} trabajando (tope ${a.budget}, {a.timeout_min} min)...", flush=True)
    with open(os.path.join(trial, "transcript.jsonl"), "w") as out, \
            open(os.path.join(trial, "agent_stderr.log"), "w") as err:
        p = subprocess.Popen(cmd, stdout=out, stderr=err, stdin=subprocess.DEVNULL)
        try:
            p.wait(a.timeout_min * 60)
        except subprocess.TimeoutExpired:
            subprocess.run(["docker", "kill", name], capture_output=True)
            p.wait()
            print("tiempo agotado: el agente se detuvo")
    return claude_result(os.path.join(trial, "transcript.jsonl"))


def run_freehand(a, h, model_id, task, url, trial, work, stamp):
    """FreeHand headless. Its home (settings, sessions, logs) is in the trial folder, outside /work."""
    home = os.path.join(trial, "freehand-home")
    os.makedirs(home)
    provider = "anthropic" if model_id.startswith("claude") else "openai-responses"
    config = {"provider": provider, "model": model_id, "reasoning_effort": a.effort,
              "mcp_servers": {"g1": {"url": url}}, "projects": {"/work": "trusted"},
              "shell_environment_policy": {"ignore_default_excludes": False},   # no *KEY* variable in commands
              "unbounded_connection_retries": False, "session_titles": "off", "model_catalog_url": None,
              "max_cost_usd": a.budget}
    json.dump(config, open(os.path.join(home, "config.json"), "w"), indent=1)
    name = f"hh-agent-{stamp}"
    cmd = ["docker", "run", "--rm", "--name", name, "--network", NETWORK, "-v", f"{work}:/work",
           "-v", f"{home}:/freehand-home", "--env-file", os.path.join(HERE, "sandbox", h["env"]), *a.net_env,
           "--user", f"{os.getuid()}:{os.getgid()}", "-e", "HOME=/tmp", "--memory", "4g", "--pids-limit", "512",
           h["image"], "-p", task["prompt"], "--json", "--provider", provider, "--model", model_id,
           "--effort", a.effort]
    print(f"agente freehand/{model_id} trabajando ({a.timeout_min} min)...", flush=True)
    t0 = time.time()
    with open(os.path.join(trial, "transcript.jsonl"), "w") as out, \
            open(os.path.join(trial, "agent_stderr.log"), "w") as err:
        p = subprocess.Popen(cmd, stdout=out, stderr=err, stdin=subprocess.DEVNULL)
        try:
            p.wait(a.timeout_min * 60)
        except subprocess.TimeoutExpired:
            subprocess.run(["docker", "kill", name], capture_output=True)
            p.wait()
            print("tiempo agotado: el agente se detuvo")
    out = dict(cost_usd=None, turns=None, agent_s=round(time.time() - t0, 1), final=None, tool_calls=0, stop=None)
    for line in open(os.path.join(trial, "transcript.jsonl")):
        try:
            d = json.loads(line)
        except ValueError:
            continue
        if d.get("type") == "tool_start":
            out["tool_calls"] += 1
        elif d.get("type") == "model_call":
            out["turns"] = d.get("turn")
        elif d.get("type") == "result":
            u = d.get("usage") or {}
            out.update(final=d.get("summary"), stop=d.get("status"), usage=u,
                       cost_usd=u.get("cost_usd", u.get("cost")))
    return out


def run(a):
    h = HARNESSES[a.harness]
    task = TASKS[a.task]
    model_id = h["models"][a.model]
    if not os.path.exists(os.path.join(HERE, "sandbox", h["env"])):
        sys.exit(f"falta sandbox/{h['env']} con las credenciales del agente; ver docs/BENCHMARK.md")
    lib, trial, work, stamp = new_trial(a.harness, a.model, a.task)
    if a.fresh:                       # start from no skills: the agent compiles what the task needs
        for sub in ("code", "memory"):
            shutil.rmtree(os.path.join(work, sub))
            os.makedirs(os.path.join(work, sub))
        a.no_promote = True
    before = set(os.listdir(os.path.join(work, "code")))
    stamp = f"{a.harness}-{a.model}-{a.task}-{stamp}"          # unique per trial: trials can run side by side
    robot, egress = f"hh-robot-{stamp}", f"hh-egress-{stamp}"
    print(f"prueba en {os.path.relpath(trial, HERE)}")
    t0 = time.time()
    ensure_network()
    start_egress(egress)
    start_robot(robot, trial, work, task["scene"], a.viewer)
    try:
        url = wait_robot(robot, trial)
        a.net_env = proxy_env(egress, robot)
        agent = globals()[h["run"]](a, h, model_id, task, url, trial, work, stamp)
        wall = round(time.time() - t0, 1)
        if task.get("kind") == "task":
            truth, hands = final_state(robot)
            compiled = sorted(d for d in os.listdir(os.path.join(work, "code"))
                              if os.path.exists(os.path.join(work, "code", d, "controller.py")) and d not in before)
            hidden = {d: hidden_verify(robot, trial, os.path.join(work, "code", d), d,
                                       skill_scene(os.path.join(work, "code", d))) for d in compiled}
        else:
            task_dir = os.path.join(work, "code", a.task)
            hidden = hidden_verify(robot, trial, task_dir, a.task, task["scene"])
    finally:
        stop(robot)
        with open(os.path.join(trial, "egress.log"), "w") as f:
            subprocess.run(["docker", "logs", egress], stdout=f, stderr=subprocess.STDOUT)
        stop(egress)
    res = dict(harness=a.harness, model=a.model, model_id=model_id, task=a.task, scene=task["scene"],
               trial=os.path.relpath(trial, HERE), wall_s=wall, budget_usd=a.budget, fresh=a.fresh, **agent)
    try:
        calls = [json.loads(l) for l in open(os.path.join(trial, "mcp_calls.jsonl"))]
    except OSError:
        calls = []
    res["mcp_calls"] = len(calls)
    if task.get("kind") == "task":
        finish_task(a, res, task, truth, hands, hidden, calls, trial, work, lib)
        return
    res["agent_verified"], res["agent_ok_runs"], res["agent_runs"] = skill_status(task_dir)
    res["hidden_ok"], res["hidden_runs"] = hidden
    res["passed"] = bool(res["agent_verified"] and res["hidden_runs"] and res["hidden_ok"] == res["hidden_runs"])
    if res["passed"] and not a.no_promote:
        promote(task_dir, work, lib, a.task, res)
    if not res["mcp_calls"] and not os.path.exists(os.path.join(task_dir, "controller.py")):
        res["not_started"] = True        # the agent never reached the robot (credentials, credits): not a trial
        json.dump(res, open(os.path.join(trial, "not_started.json"), "w"), indent=1, ensure_ascii=False)
        sys.exit(f"el agente no llegó a trabajar: {res.get('final')!r}; ver {res['trial']}")
    json.dump(res, open(os.path.join(trial, "result.json"), "w"), indent=1, ensure_ascii=False)
    record(res)
    print(json.dumps({k: res[k] for k in ("passed", "agent_verified", "hidden_ok", "hidden_runs", "cost_usd",
                                          "turns", "wall_s", "mcp_calls", "stop") if k in res}, ensure_ascii=False))


def finish_task(a, res, task, truth, hands, hidden, calls, trial, work, lib):
    """A whole task passes when its end state holds and every skill the agent compiled passes the hidden seeds."""
    res["task_ok"], res["task_state"] = task_check(truth, hands)
    res["skills"] = {d: dict(zip(("agent_verified", "agent_ok_runs", "agent_runs"),
                                 skill_status(os.path.join(work, "code", d))), hidden_ok=ok, hidden_runs=n)
                     for d, (ok, n) in hidden.items()}
    res["run_skill_calls"] = [c["args"].get("name") for c in calls if c["tool"] == "run_skill" and not c["error"]]
    res["tools_used"] = sorted({c["tool"] for c in calls})
    good = {d: v["agent_verified"] and v["hidden_runs"] and v["hidden_ok"] == v["hidden_runs"]
            for d, v in res["skills"].items()}
    res["passed"] = bool(res["task_ok"] and all(good.values()))
    if not res["mcp_calls"]:
        json.dump(res, open(os.path.join(trial, "not_started.json"), "w"), indent=1, ensure_ascii=False)
        sys.exit(f"el agente no llegó a trabajar: {res.get('final')!r}; ver {res['trial']}")
    for d, ok in good.items():
        if ok and not a.no_promote:
            promote(os.path.join(work, "code", d), work, lib, d, res)
    json.dump(res, open(os.path.join(trial, "result.json"), "w"), indent=1, ensure_ascii=False)
    record(res)
    print(json.dumps({k: res.get(k) for k in ("passed", "task_ok", "task_state", "skills", "run_skill_calls",
                                              "cost_usd", "turns", "wall_s", "mcp_calls", "stop")},
                     ensure_ascii=False, indent=1))


def smoke(a):
    """Plumbing and isolation check, no model call and no cost."""
    lib, trial, work, stamp = new_trial("smoke", "none", "open_drawer")
    robot, egress = f"hh-robot-{stamp}", f"hh-egress-{stamp}"
    ensure_network()
    start_egress(egress)
    start_robot(robot, trial, work, "cajon", False)
    net = ["--network", NETWORK, *proxy_env(egress, robot)]
    fh_img, cc_img = HARNESSES["freehand"]["image"], HARNESSES["claude-code"]["image"]
    probe = ("import sys,urllib.request\n"
             "for u in sys.argv[1:]:\n"
             "    try:\n"
             "        urllib.request.urlopen(u, timeout=8); r='responde'\n"
             "    except urllib.error.HTTPError as e: r=f'responde (HTTP {e.code})'\n"
             "    except Exception as e: r=f'bloqueado ({type(e).__name__})'\n"
             "    print(f'  {u}: {r}')")
    try:
        url = wait_robot(robot, trial)
        home = os.path.join(trial, "fh")
        os.makedirs(home)
        json.dump({"mcp_servers": {"g1": {"url": url}}}, open(os.path.join(home, "config.json"), "w"))
        print("FreeHand llama una herramienta del robot por MCP:", flush=True)
        subprocess.run(["docker", "run", "--rm", *net, "-v", f"{home}:/freehand-home", "--user",
                        f"{os.getuid()}:{os.getgid()}", "-e", "HOME=/tmp", fh_img, "mcp", "call", "g1", "status", "{}"])
        print("salida a internet desde el sandbox (por el proxy):", flush=True)
        subprocess.run(["docker", "run", "--rm", *net, "--entrypoint", "python", fh_img, "-c", probe,
                        "https://api.anthropic.com/v1/models", "https://api.openai.com/v1/models",
                        "https://github.com", "https://raw.githubusercontent.com"])
        print("salida directa, sin proxy:", flush=True)
        subprocess.run(["docker", "run", "--rm", "--network", NETWORK, "--entrypoint", "python", fh_img, "-c", probe,
                        "https://api.anthropic.com/v1/models"])
        print("Claude Code sin credencial (debe llegar a la API y fallar por autenticación):", flush=True)
        r = subprocess.run(["docker", "run", "--rm", *net, "-e", "ANTHROPIC_API_KEY=invalid", "--user",
                            f"{os.getuid()}:{os.getgid()}", "-e", "HOME=/tmp/home", cc_img, "-p", "hola"],
                           capture_output=True, text=True, timeout=120)
        print("  " + (r.stdout + r.stderr).strip()[:300])
        print("dentro del contenedor del robot (donde corre el código del agente):", flush=True)
        robot_exec(robot, "echo \"  bytes de selftest_drawer.py: $(wc -c < selftest_drawer.py)\"; "
                          "echo \"  bytes de docs/ROADMAP.md: $(cat docs/ROADMAP.md 2>/dev/null | wc -c)\"; "
                          "echo \"  archivos en bench/: $(ls -A bench | wc -l)\"; "
                          "echo \"  variables ANTHROPIC: $(env | grep -c ANTHROPIC)\"")
        print("registro del proxy:", flush=True)
        subprocess.run(["docker", "logs", egress])
    finally:
        stop(robot)
        stop(egress)
    shutil.rmtree(os.path.dirname(os.path.dirname(os.path.dirname(trial))))
    shutil.rmtree(lib)


def hidden_verify(robot, trial, task_dir, task, scene):
    """Run the agent's controller on seeds it never saw. (OK runs, runs); (0, 0) without a controller."""
    if not os.path.exists(os.path.join(task_dir, "controller.py")):
        return 0, 0
    hidden = os.path.join(trial, "hidden", task)
    os.makedirs(hidden)
    for f in ("controller.py", "TASK.md"):
        if os.path.exists(os.path.join(task_dir, f)):
            shutil.copy(os.path.join(task_dir, f), hidden)
    print(f"verificación oculta: {HIDDEN_RUNS} semillas desde {HIDDEN_SEED}", flush=True)
    robot_exec(robot, f"python run_skill.py {in_box(hidden)} --verify --scenes {scene} --seeds {HIDDEN_RUNS} "
                      f"--seed-start {HIDDEN_SEED} --port 55690 > {in_box(trial)}/hidden_{task}.log 2>&1")
    log = os.path.join(hidden, "runs.jsonl")
    runs = [json.loads(l) for l in open(log)] if os.path.exists(log) else []
    return sum(r["ok"] for r in runs), len(runs)


def promote(task_dir, work, lib, task, res):
    """Copy a skill that passed both verifications into the model's library, unless one is there already."""
    dest = os.path.join(lib, "code", task)
    if skill_status(dest)[0]:
        return
    shutil.copytree(task_dir, dest, dirs_exist_ok=True, ignore=shutil.ignore_patterns("__pycache__"))
    mem = os.path.join(work, "memory", f"{task}.md")
    if os.path.exists(mem):
        shutil.copy(mem, os.path.join(lib, "memory"))
    with open(os.path.join(dest, "PROVENANCE.json"), "w") as f:
        json.dump({k: res.get(k) for k in ("harness", "model_id", "task", "trial", "cost_usd", "turns", "wall_s",
                                           "hidden_ok", "hidden_runs")}, f, indent=1)
    res["promoted"] = True
    print(f"skill copiada a {os.path.relpath(dest, HERE)}")


def record(res):
    sys.path.insert(0, HERE)
    from measurements import append
    if "task_ok" in res:
        skills = "; ".join(f"{d} hidden {v['hidden_ok']}/{v['hidden_runs']}" for d, v in res["skills"].items())
        exp, notes = f"Bench: task {res['task']}", (f"end state ok {res['task_ok']}; compiled: {skills or 'none'}; "
                                                    f"run_skill {res['run_skill_calls']}")
    else:
        exp, notes = f"Bench: compile {res['task']}", (f"agent verified {res['agent_verified']}; hidden seeds "
                                                       f"{res['hidden_ok']}/{res['hidden_runs']}")
    append(experiment=exp, component=res["harness"], backend="sim",
           model=res["model_id"], runs=1, ok=int(res["passed"]), median_s=res["wall_s"], max_s=res["wall_s"],
           cost_usd=res["cost_usd"] if res["cost_usd"] is not None else "", turns=res["turns"] or "",
           command=f"bench.py run --harness {res['harness']} --model {res['model']} --task {res['task']}"
                   + (" --fresh" if res.get("fresh") else ""),
           notes=f"{notes}; {res['mcp_calls']} MCP calls; {res['trial']}")


def report(a):
    rows = {}
    for path in sorted(glob.glob(os.path.join(HERE, "runs", "bench", "*", "*", "*", "*", "result.json"))):
        r = json.load(open(path))
        rows.setdefault((r["harness"], r["model"], r["task"]), []).append(r)
    if not rows:
        print("no hay pruebas todavía")
    total = sum(r["cost_usd"] or 0 for rs in rows.values() for r in rs)
    by_harness = {}
    for (harness, _, _), rs in rows.items():
        by_harness[harness] = by_harness.get(harness, 0) + sum(r["cost_usd"] or 0 for r in rs)
    print(f"gasto total en agentes: ${total:.2f} (" + ", ".join(f"{h} ${c:.2f}" for h, c in sorted(by_harness.items()))
          + "); Claude Code con token de suscripción usa tu límite, no créditos")
    for (harness, model, task), rs in sorted(rows.items()):
        costs = [r["cost_usd"] for r in rs if r["cost_usd"] is not None]
        mins = [r["wall_s"] / 60 for r in rs]
        print(f"{harness:12s} {model:8s} {task:14s} {sum(r['passed'] for r in rs)}/{len(rs)} pasaron, "
              f"costo mediano ${statistics.median(costs) if costs else float('nan'):.2f}, "
              f"tiempo mediano {statistics.median(mins):.1f} min")


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    r = sub.add_parser("run", help="una prueba: el agente compila una skill en su sandbox")
    r.add_argument("--harness", choices=sorted(HARNESSES), default="claude-code")
    r.add_argument("--model", required=True)
    r.add_argument("--task", choices=sorted(TASKS), required=True)
    r.add_argument("--budget", type=float, default=3.0, help="tope de costo del agente en USD (Claude Code: --max-budget-usd; FreeHand: max_cost_usd)")
    r.add_argument("--timeout-min", type=float, default=90)
    r.add_argument("--effort", default="high", help="freehand: esfuerzo de razonamiento (low..max)")
    r.add_argument("--viewer", action="store_true", help="visor MuJoCo de la escena del agente")
    r.add_argument("--no-promote", action="store_true", help="no copiar la skill a la biblioteca del modelo")
    r.add_argument("--fresh", action="store_true", help="empezar sin skills (y sin copiar nada a la biblioteca)")
    sub.add_parser("report", help="resumen de todas las pruebas")
    sub.add_parser("smoke", help="prueba la conexión sandbox -> robot sin agente y sin costo")
    a = ap.parse_args()
    if a.cmd == "run":
        if a.model not in HARNESSES[a.harness]["models"]:
            ap.error(f"modelos de {a.harness}: {sorted(HARNESSES[a.harness]['models'])}")
        run(a)
    elif a.cmd == "smoke":
        smoke(a)
    else:
        report(a)


if __name__ == "__main__":
    main()
