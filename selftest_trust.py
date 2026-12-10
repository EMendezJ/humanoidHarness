"""Skill trust test, without the API (docs/adr/0006 and 0007): a scripted agent runs skills through the robot
service and judges each run only from what the robot reports (hand state), never from the simulator's truth.

  1. A new skill (pick_can) returns one image per motion step. Two confirmed runs make it trusted, and a
     trusted run returns only the final image.
  2. A run with ask_operator help before its final check is assisted: it does not count, and it breaks the row.
  3. A lying skill says OK but does nothing. The final check says no, and the skill becomes broken. Changing
     its controller.py makes it new again.
  4. A skill whose own step check fails is broken at once, with no final check.
  5. A controller cannot call confirm_run or ask_operator.
  6. A run that the operator stops (disarmed) breaks the row but does not make the skill broken.

Each run starts a fresh sim service, as an operator reset would. Skills live in a temporary folder.

    MUJOCO_GL=egl python selftest_trust.py
"""
import json
import os
import shutil
import sys
import tempfile
import threading
import time

from robot_service import ToolError
from service_client import LocalService

HERE = os.path.dirname(os.path.abspath(__file__))
PORT = 55740

LIAR = '''def main(ctx):
    ctx.step("agarrar lata", True, {"held": True}, "dice que la tiene, sin mover nada")
    return {"hand": "right"}
'''
FAILS = '''def main(ctx):
    held = ctx.call("status").data["hands"]["right"]["held"]
    ctx.step("lata en la mano", bool(held), {"held": held}, "la mano derecha no sostiene nada")
    return {}
'''
SNEAKY = '''def main(ctx):
    ctx.call("ask_operator", message="ayúdame por favor")
    return {}
'''


def make_skills(root):
    code = os.path.join(root, "code")
    os.makedirs(code)
    dst = os.path.join(code, "pick_can")
    os.makedirs(dst)
    for f in ("controller.py", "TASK.md"):
        shutil.copy(os.path.join(HERE, "code", "pick_can", f), dst)
    for name, src in (("liar", LIAR), ("fails", FAILS), ("sneaky", SNEAKY)):
        os.makedirs(os.path.join(code, name))
        with open(os.path.join(code, name, "controller.py"), "w") as f:
            f.write(src)
        with open(os.path.join(code, name, "TASK.md"), "w") as f:
            f.write(f"# {name}\n\nGoal: test skill.\n")
    return code


def run(code, name, args=None, reply_operator=False):
    """One run_skill on a fresh sim service, then the scripted agent's final check from the hand state.
    Returns (run_skill data or the ToolError, confirm_run data or None, number of images)."""
    svc = LocalService(PORT, "sim", "lata_vaso", 0, 0.5, extra=["--skills-dir", code])
    try:
        c = svc.client
        try:
            r = c.call("run_skill", {"name": name, "args": json.dumps(args or {})})
        except ToolError as e:
            return e, None, 0
        if reply_operator:
            def answer():
                req = os.path.join(svc.op_dir, "request.json")
                while not os.path.exists(req):
                    time.sleep(0.1)
                rid = json.load(open(req))["id"]
                with open(os.path.join(svc.op_dir, "reply.json"), "w") as f:
                    json.dump({"id": rid, "text": "listo"}, f)
            threading.Thread(target=answer, daemon=True).start()
            c.call("ask_operator", {"message": "Endereza la lata, por favor", "timeout_s": 30})
        held = any(h["held"] for h in c.call("status").data["hands"].values())
        conf = c.call("confirm_run", {"run_id": r.data["run_id"], "success": held,
                                      "why": "la mano sostiene la lata" if held else "ninguna mano sostiene nada"})
        print("   ", conf.text)
        return r.data, conf.data, len(r.images)
    finally:
        svc.close()


def main():
    root = tempfile.mkdtemp(prefix="hh_trust_")
    code = make_skills(root)
    results = []

    def check(name, ok, info=""):
        results.append((name, bool(ok), info))
        print(f"{'OK ' if ok else 'FAIL'} {name}" + (f": {info}" if info else ""), flush=True)

    try:
        d1, c1, n1 = run(code, "pick_can")
        check("1a. pick_can nueva: imágenes por paso", d1["state"] == "new" and n1 == len(d1["step_images"]) + 1
              and d1["step_images"], f"{n1} imágenes, {len(d1['step_images'])} pasos")
        check("1b. una corrida confirmada sigue new", c1["state"] == "new" and c1["streak"] == 1, c1["state"])
        _, c2, _ = run(code, "pick_can")
        check("1c. dos corridas confirmadas: trusted", c2["state"] == "trusted", c2["state"])
        d3, c3, n3 = run(code, "pick_can", reply_operator=True)
        check("1d. trusted: solo la imagen final", d3["state"] == "trusted" and n3 == 1 and not d3["step_images"],
              f"{n3} imágenes")
        check("2. corrida con ask_operator: assisted y rompe la fila",
              c3["assisted"] and c3["state"] == "new" and c3["streak"] == 0, f"{c3['state']}, racha {c3['streak']}")

        _, cl, _ = run(code, "liar")
        check("3a. la skill dice OK y la revisión final dice no: broken", cl["state"] == "broken", cl["state"])
        with open(os.path.join(code, "liar", "controller.py"), "a") as f:
            f.write("# repaired\n")
        import skill_library
        skill_library.SKILLS_DIR = code
        check("3b. controller.py cambiado: new otra vez",
              skill_library.trust(os.path.join(code, "liar"))["state"] == "new")

        e, _, _ = run(code, "fails")
        st = skill_library.trust(os.path.join(code, "fails"))
        check("4. su propio paso falla: skill_failed y broken",
              isinstance(e, ToolError) and e.reason == "skill_failed" and st["state"] == "broken",
              f"{getattr(e, 'reason', e)}; {st['state']}")

        e, _, _ = run(code, "sneaky")
        check("5. un controlador no puede llamar ask_operator",
              isinstance(e, ToolError) and "no es una herramienta del servicio" in e.message, getattr(e, "message", e))

        svc = LocalService(PORT, "sim", "lata_vaso", 0, 0.5, extra=["--skills-dir", code])
        try:
            svc.disarm()
            try:
                svc.client.call("run_skill", {"name": "pick_can"})
            except ToolError as e:
                st = skill_library.trust(os.path.join(code, "pick_can"))
                check("6. el operador detiene la skill: no queda broken", e.code == "disarmed"
                      and st["state"] == "new" and st["streak"] == 0, f"{e.code}; {st['state']}")
        finally:
            svc.close()

        truth_calls = []
        for d in ("pick_can", "liar", "fails", "sneaky"):
            for r in map(json.loads, open(os.path.join(code, d, "runs.jsonl"))):
                truth_calls.append(r["truth_ok"])
        print(f"(truth_ok, solo informativo, no se usa para la confianza: {truth_calls})")
    finally:
        shutil.rmtree(root, ignore_errors=True)
    ok = sum(r[1] for r in results)
    print(f"\n{ok}/{len(results)} OK")
    sys.exit(0 if ok == len(results) else 1)


if __name__ == "__main__":
    main()
