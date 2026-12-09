"""find_objects test, without the API: the service finds every object of each sim scene, and the result is
compared with the simulator's ground truth (sim_objects).

Per scene: one found object per real object, each within 2 cm (3D) of the real centre, with the colour in its
name (lata_verde -> verde), and no extra objects. In the first scene, the right hand then picks the object
found nearest to the can, and find_objects must no longer report it (a held object is not on the table).

    MUJOCO_GL=egl python selftest_find.py [--seeds 3] [--scenes lata_vaso] [--port 55640] [--seg-host 127.0.0.1]
"""
import argparse
import sys

import numpy as np

from robot_sim import SCENES
from service_client import LocalService as Service

MAX_ERR = 0.02   # m, 3D distance from the found position to the real centre


def check_scene(svc, scene):
    real = {k: np.array(v) for k, v in svc.client.call("sim_objects").data.items()}
    data = svc.client.call("find_objects", {"text": "verde"}).data
    found = data["objects"]
    out, errors = [], []
    used = set()
    for name, p in real.items():
        if not found:
            out.append((f"{scene} {name}", False, "no encontró ningún objeto"))
            continue
        errs = [np.linalg.norm(np.array(o["position"]) - p) for o in found]
        i = int(np.argmin(errs))
        o = found[i]
        used.add(i)
        errors.append(errs[i])
        color_ok = name.split("_")[1].startswith(o["color"][:4])   # amarilla / amarillo
        ok = errs[i] < MAX_ERR and color_ok
        out.append((f"{scene} {name}", ok,
                    f"error {errs[i] * 100:.1f} cm, color {o['color']}, alto {o['height_m'] * 100:.1f} cm, "
                    f"ancho {o['width_m'] * 100:.1f} cm, pixel {o['pixel']}, {o['source']}"))
    extra = [o for i, o in enumerate(found) if i not in used]
    out.append((f"{scene} sin objetos de más", not extra,
                f"{len(found)} encontrados en {data['seconds']:.2f} s"
                + (f"; de más: {[(o['color'], o['position']) for o in extra]}" if extra else "")))
    matches = [o["color"] for o in found if o["match"]]
    out.append((f"{scene} texto 'verde'", matches == ["verde"] * ("lata_verde" in real), f"coinciden: {matches}"))
    return out, found, real, errors


def held_not_found(svc, found, real):
    """Pick the can at the pixel find_objects gave, then find again: the can must be gone."""
    can = min(found, key=lambda o: np.linalg.norm(np.array(o["position"]) - real["lata_verde"]))
    u, v = can["pixel"]
    svc.client.call("pick", {"x": u, "y": v, "hand": "right", "object": "lata"})
    after = svc.client.call("find_objects").data["objects"]
    near = [o for o in after if np.linalg.norm(np.array(o["position"][:2]) - real["lata_verde"][:2]) < 0.06]
    return ("lata sostenida no aparece", not near and len(after) == len(found) - 1,
            f"pick en {can['pixel']}; después {len(after)} objeto(s)")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--scenes", help="lista separada por comas (default: todas las que tienen objetos)")
    ap.add_argument("--seeds", type=int, default=1, help="semillas por escena (mueven los objetos hasta 8 mm)")
    ap.add_argument("--port", type=int, default=55640)
    ap.add_argument("--seg-host", help="servidor SAM2 (segment.py serve); sin él solo se prueba la profundidad")
    ap.add_argument("--record", action="store_true", help="anota tiempo y error en docs/measurements.csv")
    a = ap.parse_args()
    scenes = a.scenes.split(",") if a.scenes else [s for s in SCENES if SCENES[s]]
    extra = ["--seg-host", a.seg_host] if a.seg_host else []
    results, times, errors, good_runs = [], [], [], 0
    for k, scene in enumerate(scenes):
        for seed in range(a.seeds):
            svc = Service(a.port, "sim", scene, seed, 0.5, extra=extra)
            try:
                out, found, real, errs = check_scene(svc, f"{scene}/{seed}")
                results += out
                errors += errs
                good_runs += all(passed for _, passed, _ in out)
                times.append(svc.client.call("find_objects").data["seconds"])
                if k == 0 and seed == 0 and "lata_verde" in real:
                    results.append(held_not_found(svc, found, real))
            finally:
                svc.close()
    ok = 0
    for name, passed, info in results:
        ok += passed
        print(f"{name:34s} {'OK ' if passed else 'FAIL'} {info}", flush=True)
    print(f"\ntiempo por llamada: mediana {np.median(times):.2f} s, máximo {max(times):.2f} s "
          f"({'SAM2' if a.seg_host else 'solo profundidad'})")
    print(f"{ok}/{len(results)} OK find_objects")
    if a.record:
        from measurements import append
        append(experiment=f"find_objects{' with SAM2' if a.seg_host else ', depth only'}, {len(scenes)} scenes x "
                          f"{a.seeds} seeds", component="find_objects" + (" + SAM2" if a.seg_host else ""),
               backend="sim", model="sam2.1_hiera_tiny" if a.seg_host else "none", runs=len(times),
               ok=good_runs, median_s=float(np.median(times)), max_s=float(max(times)),
               error_cm=100 * max(errors) if errors else "", command="selftest_find.py " + " ".join(sys.argv[1:]),
               notes=f"{ok}/{len(results)} checks; 3D error {100 * min(errors):.1f}-{100 * max(errors):.1f} cm"
                     if errors else f"{ok}/{len(results)} checks")
    sys.exit(0 if ok == len(results) else 1)


if __name__ == "__main__":
    main()
