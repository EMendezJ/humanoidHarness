from run_skill import SkillFailed

# --- Constantes (de la exploración, memory/open_drawer.md) ---
MIN_OPEN_M = 0.17          # el cajón debe quedar abierto al menos 17 cm
GRIP_Y_OFFSET = 0.023      # agarrar la jaladera 2.3 cm hacia el lado de la mano (al centro, el brazo choca)
APPROACH_BACK = 0.063      # pre-agarre: 6.3 cm delante (hacia el robot) de la jaladera
GRIP_Z_OFFSET = -0.0125    # TCP 1.25 cm bajo el centro de la jaladera al cerrar
CLEAR_R = 0.08             # radio permitido junto al mueble (los dedos pasan la cara del cajón)
# Tramos de jalado: (cuánto atrás de la jaladera original, yaws a probar). Más yaw evita que el codo choque.
PULL_STEPS = [(0.093, [0, 20, 35]), (0.143, [20, 35, 45]), (0.193, [35, 45, 20])]
RETRY_CODES = {"self_collision", "unreachable", "hand_clearance"}


def _find_handle(ctx):
    objs = ctx.call("find_objects", text="jaladera").data["objects"]
    hs = [o for o in objs if o.get("handle")]
    if not hs:
        raise SkillFailed("no veo ningún mueble con jaladera")
    return max(hs, key=lambda o: o["area_px"])["handle"]


def _move(ctx, **kw):
    return ctx.call("move_tcp", **kw)


def _try_yaws(ctx, yaws, **kw):
    last = None
    for yaw in yaws:
        try:
            return _move(ctx, yaw=yaw, **kw)
        except Exception as e:
            why = f"{getattr(e, 'code', '')} {getattr(e, 'reason', '')} {e}"
            if not any(c in why for c in RETRY_CODES):
                raise
            last = e
    raise last


def main(ctx):
    h = _find_handle(ctx)
    hx, hy, hz = h["position"]
    hand = "right" if hy <= 0 else "left"
    side = -1 if hand == "right" else 1
    gy = hy + side * GRIP_Y_OFFSET
    gz = hz + GRIP_Z_OFFSET

    # dedos a medio doblar para acercarse (abiertos, la punta toca la cara del mueble)
    ctx.call("set_hand", hand=hand, position="hook")
    _try_yaws(ctx, [0, 15, 30], hand=hand, x=hx - APPROACH_BACK, y=gy, z=hz)
    _try_yaws(ctx, [0, 15], hand=hand, x=hx, y=gy, z=gz, mode="line", clear_radius=CLEAR_R)
    ctx.call("set_hand", hand=hand, position="open")
    r = ctx.call("set_hand", hand=hand, position="closed", object="jaladera", fixed=True)
    if not r.data.get("held"):
        raise SkillFailed("no pude agarrar la jaladera")

    pulled = 0.0
    for back, yaws in PULL_STEPS:
        r = _try_yaws(ctx, yaws, hand=hand, x=hx - back, y=gy, z=gz, mode="line", clear_radius=CLEAR_R)
        pulled += r.data.get("moved_m", 0.0)

    ctx.call("set_hand", hand=hand, position="open")
    ctx.call("home")

    h2 = _find_handle(ctx)
    opened = hx - h2["position"][0]
    js = ctx.call("joint_state").data
    held = {k: js[k]["held"] for k in ("left", "right")}
    if any(held.values()):
        raise SkillFailed(f"una mano sigue sosteniendo algo: {held}")
    if opened < MIN_OPEN_M:
        raise SkillFailed(f"el cajón solo se abrió {opened:.3f} m")
    return {"hand": hand, "opened_m": round(opened, 4), "pulled_m": round(pulled, 4), "held": held}


def check(before, after, result):
    opened = after["cajon_abierto_m"][0] - before["cajon_abierto_m"][0]
    hands_free = isinstance(result, dict) and not any((result.get("held") or {}).values())
    return after["cajon_abierto_m"][0] >= MIN_OPEN_M and opened > 0 and hands_free
