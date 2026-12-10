from run_skill import SkillFailed

HAND = "right"
GRASP_DY = -0.023      # agarrar la jaladera 2.3 cm a la derecha de su centro: en el centro el hombro choca con el torso
APPROACH_DZ = 0.075    # altura sobre la jaladera para llegar desde arriba antes de bajar en línea
PRE_DX = -0.06         # pre-aproximación 6 cm antes de la jaladera (hacia el robot)
PRE_DZ = 0.08          # y 8 cm por encima
CLEAR = 0.06           # clear_radius para entrar junto a la jaladera y para jalarla
PULL_1 = 0.10          # primer tramo de jalón, con yaw 0
PULL_2 = 0.15          # segundo tramo, con yaw 30 (sin yaw el codo choca con el torso)
PULL_FINAL = [0.20, 0.19, 0.185, 0.18, 0.175]  # tramo final: lo más lejos que se pueda
PULL_YAW = 30          # giro de los dedos que saca el codo del torso al jalar cerca del cuerpo
LIFT_DZ = 0.075        # subir la mano tras soltar para salir de la jaladera
MIN_OPEN = 0.17        # apertura mínima pedida (m)


def _refusal(e):
    return getattr(e, "code", None) is not None


def _drawer(ctx):
    objs = [o for o in ctx.objects("jaladera") if o.get("handle")]
    if not objs:
        raise SkillFailed("no encuentro un mueble con jaladera")
    return objs[0]


def main(ctx):
    obj = _drawer(ctx)
    h = obj["handle"]
    hx, hy, hz = h["position"]
    face0 = h["face_x"]

    ctx.call("set_hand", hand=HAND, position="hook")

    # aproximación: delante y arriba, encima de la jaladera, y bajada en línea
    ctx.call("move_tcp", hand=HAND, x=hx + PRE_DX, y=hy + GRASP_DY, z=hz + PRE_DZ)
    gy = None
    for dy in (GRASP_DY, GRASP_DY - 0.01, GRASP_DY + 0.01):
        try:
            ctx.call("move_tcp", hand=HAND, x=hx, y=hy + dy, z=hz + APPROACH_DZ)
            ctx.call("move_tcp", hand=HAND, x=hx, y=hy + dy, z=hz, mode="line", clear_radius=CLEAR)
            gy = hy + dy
            break
        except Exception as e:
            if not _refusal(e):
                raise
    if gy is None:
        raise SkillFailed("no pude llegar a la jaladera")

    r = ctx.call("set_hand", hand=HAND, position="closed", object="jaladera", fixed=True)
    if r.data.get("held") != "jaladera":
        raise SkillFailed("la mano no quedó sosteniendo la jaladera")

    # jalón por tramos
    ctx.call("move_tcp", hand=HAND, x=hx - PULL_1, y=gy, z=hz, mode="line", clear_radius=CLEAR)
    ctx.call("move_tcp", hand=HAND, x=hx - PULL_2, y=gy, z=hz, mode="line", clear_radius=CLEAR, yaw=PULL_YAW)
    last_x = hx - PULL_2
    for d in PULL_FINAL:
        x = max(hx - d, 0.12)
        try:
            r = ctx.call("move_tcp", hand=HAND, x=x, y=gy, z=hz, mode="line", clear_radius=CLEAR, yaw=PULL_YAW)
            last_x = r.data["reached"][0]
            break
        except Exception as e:
            if not _refusal(e):
                raise

    # soltar, salir hacia arriba y volver a la pose de espera
    ctx.call("set_hand", hand=HAND, position="open")
    try:
        ctx.call("move_tcp", hand=HAND, x=last_x, y=gy, z=hz + LIFT_DZ, mode="line", clear_radius=CLEAR,
                 yaw=PULL_YAW)
    except Exception as e:
        if not _refusal(e):
            raise
    ctx.call("home")

    # prueba de éxito: apertura medida por el frente del cajón y manos vacías
    after = _drawer(ctx)
    opened = face0 - after["handle"]["face_x"]
    hands = ctx.call("status").data["hands"]
    held = {k: v.get("held") for k, v in hands.items()}
    if any(held.values()):
        raise SkillFailed(f"una mano sigue sosteniendo algo: {held}")
    if opened < MIN_OPEN:
        raise SkillFailed(f"el cajón solo abrió {opened:.3f} m")
    return {"hand": HAND, "opened_m": round(opened, 3), "held": held}


def _opening(state):
    v = state["cajon_abierto_m"]
    if isinstance(v, (list, tuple)):
        return max(abs(c) for c in v)
    return float(v)


def check(before, after, result):
    if _opening(after) < MIN_OPEN:
        return False
    if any((result or {}).get("held", {}).values()):
        return False
    for cup in ("vaso_rojo", "vaso_azul"):
        if cup in before and cup in after:
            d = sum((a - b) ** 2 for a, b in zip(after[cup], before[cup])) ** 0.5
            if d > 0.02:
                return False
    return True
