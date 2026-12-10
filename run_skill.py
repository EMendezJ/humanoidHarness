"""Run and verify compiled skills: code/<task>/controller.py, plain Python that calls only service tools.

A controller defines

    def main(ctx, **args) -> dict          # the task; raise SkillFailed (or any error) when it fails
    def check(before, after, result)       # optional, sim only: True when the task really happened

`ctx.call(tool, **args)` calls a high- or low-level service tool and returns its ToolResult (`.text`, `.data`,
`.images`); a refusal raises ToolError with `.code` and `.reason`. `ctx.objects(text)` is `find_objects` data.
`check` gets the simulator's ground truth (`sim_objects`, name -> [x, y, z]) from before and after main, and
main's result. Every run is appended to code/<task>/runs.jsonl. --verify is the sim verification: 2 runs of
the current controller.py (same sha256) OK, judged with check(). The trust state (new, trusted, broken) comes
from the agent's confirmed runs instead (skill_library.trust, docs/adr/0006). A run here on a running service
can make a skill broken when it fails, but its success counts for trust only after an agent confirms it.

Inside main, ctx.step(name, ok, measured, why) records one step's own check and ends the run when not ok.

    python run_skill.py code/pick_can                           # once, against the service on 127.0.0.1:55620
    python run_skill.py code/pick_can --verify --scenes lata_vaso,lata_caja --seeds 2 --depth-shift 8
    python run_skill.py --status                                # every skill and whether it is verified
"""
import argparse
import glob
import json
import os
import sys

from robot_service import DEFAULT_PORT
from service_client import ServiceClient, LocalService
from skill_library import HERE, TRUST_RUNS, VERIFY_RUNS, SkillFailed, run_once, status, trust   # SkillFailed: for controllers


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
    ap.add_argument("--seed-start", type=int, default=0,
                    help="--verify: primera semilla; el benchmark usa semillas que el agente no vio (100+)")
    ap.add_argument("--seg-host", help="--verify: servidor SAM2")
    ap.add_argument("--port", type=int, default=55650, help="--verify: puerto del servicio propio")
    ap.add_argument("--status", action="store_true", help="lista las skills de code/ y si están verificadas")
    ap.add_argument("--record", action="store_true", help="anota tiempo y resultado en docs/measurements.csv")
    a = ap.parse_args()
    if a.status or not a.task:
        for d in sorted(glob.glob(os.path.join(HERE, "code", "*", "controller.py"))):
            d = os.path.dirname(d)
            ok, good, n = status(d)
            tr = trust(d)
            print(f"{os.path.relpath(d, HERE):30s} {tr['state']:8s} ({tr['streak']} de {TRUST_RUNS} corridas "
                  f"confirmadas seguidas); simulación: {'verificada' if ok else 'sin verificar'} ({good} de {n} OK)")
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
            for seed in range(a.seed_start, a.seed_start + a.seeds):
                svc = LocalService(a.port, "sim", scene, seed, 0.5, extra=extra)
                try:
                    print(f"== {scene} semilla {seed} depth_shift {a.depth_shift}", flush=True)
                    results.append(run_once(a.task, svc.client, args)[0])
                finally:
                    svc.close()
    else:
        host, port = a.service.split(":")
        results.append(run_once(a.task, ServiceClient(host, int(port), client="skill"), args, source="cli")[0])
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
