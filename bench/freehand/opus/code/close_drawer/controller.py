from run_skill import SkillFailed

# --- Constantes (de la exploración, memory/close_drawer.md) ---
MAX_OPEN_M = 0.02          # éxito: el cajón queda abierto menos de 2 cm
GRIP_Y_OFFSET = 0.023      # agarrar la jaladera 2.3 cm hacia el lado de la mano (al centro, el brazo choca)
GRIP_Z_OFFSET = -0.0125    # TCP 1.25 cm bajo el centro de la jaladera al cerrar
CLEAR_R = 0.08             # radio permitido junto al mueble (los dedos pasan la cara del cajón)
# Pose de espera lateral (respecto a la jaladera): desde la pose de espera directo a la jaladera la mano roza
# el borde de la cara del cajón (hand_clearance) o el brazo choca con el torso; desde aquí sí entra en línea.
STAGE = (-0.042, 0.194, 0.002)      # (dx, lateral hacia el lado de la mano, dz), yaw 0, modo free
# Entrada en línea hasta la jaladera (dx, lateral hacia el lado de la mano, dz), yaw 35 (dedos hacia el centro)
APPROACH = [(-0.032, 0.094, 0.002), (-0.012, 0.054, -0.008)]
APPROACH_YAWS = [35, 40, 30]
# Tramos de empuje: (cuánto adelante de la jaladera original, yaws a probar). Cerca del cuerpo hace falta yaw.
PUSH_STEPS = [(0.05, [35, 45, 20]), (0.10, [20, 35, 0]), (0.15, [0, 20, 35])]
# Último tramo: más allá del cierre (cajón abierto ~20 cm + 2.5 cm de sobre-empuje); el cajón se detiene en
# el tope del mueble y la mano sigue. Si no alcanza, se acorta de 0.5 en 0.5 cm hasta 0.20.
PUSH_FINAL = [0.225, 0.22, 0.215, 0.21, 0.205, 0.20]
OVERSHOOT_MIN = 0.015      # la mano debe pasar a la jaladera al menos 1.5 cm: el cajón topó (cerrado)
MIN_PUSHED = 0.10          # la jaladera debe avanzar al menos 10 cm
RETRY_CODES = {"self_collision", "unreachable", "hand_clearance"}


def _handles(ctx):
    objs = ctx.call("find_objects", text="jaladera").data["objects"]
    return [o for o in objs if o.get("handle")]


def _retryable(e):
    why = f"{getattr(e, 'code', '')} {getattr(e, 'reason', '')} {e}"
    return any(c in why for c in RETRY_CODES)


def _try_yaws(ctx, yaws, **kw):
    last = None
    for yaw in yaws:
        try:
            return ctx.call("move_tcp", yaw=yaw, **kw)
        except Exception as e:
            if not _retryable(e):
                raise
            last = e
    raise last


def main(ctx):
    hs = _handles(ctx)
    if not hs:
        raise SkillFailed("no veo ningún mueble con jaladera")
    h = max(hs, key=lambda o: o["area_px"])["handle"]
    hx, hy, hz = h["position"]
    hand = "right" if hy <= 0 else "left"
    side = -1 if hand == "right" else 1
    gy = hy + side * GRIP_Y_OFFSET
    gz = hz + GRIP_Z_OFFSET

    # acercarse con los dedos a medio doblar: pose lateral, luego en línea hasta la jaladera
    ctx.call("set_hand", hand=hand, position="hook")
    dx, dy, dz = STAGE
    _try_yaws(ctx, [0, 15, 30], hand=hand, x=hx + dx, y=hy + side * dy, z=hz + dz)
    for dx, dy, dz in APPROACH:
        _try_yaws(ctx, APPROACH_YAWS, hand=hand, x=hx + dx, y=hy + side * dy, z=hz + dz,
                  mode="line", clear_radius=CLEAR_R)
    _try_yaws(ctx, APPROACH_YAWS, hand=hand, x=hx, y=gy, z=gz, mode="line", clear_radius=CLEAR_R)
    ctx.call("set_hand", hand=hand, position="open")
    r = ctx.call("set_hand", hand=hand, position="closed", object="jaladera", fixed=True)
    if not r.data.get("held"):
        raise SkillFailed("no pude agarrar la jaladera")

    # empujar en tramos en línea
    for fwd, yaws in PUSH_STEPS:
        _try_yaws(ctx, yaws, hand=hand, x=hx + fwd, y=gy, z=gz, mode="line", clear_radius=CLEAR_R)
    last = None
    for fwd in PUSH_FINAL:
        try:
            last = _try_yaws(ctx, [0, 10, 20], hand=hand, x=hx + fwd, y=gy, z=gz, mode="line", clear_radius=CLEAR_R)
            break
        except Exception as e:
            if not _retryable(e):
                raise
    if last is None:
        raise SkillFailed("no alcancé a empujar el cajón hasta el final")
    hand_x = last.data["reached"][0]

    ctx.call("set_hand", hand=hand, position="open")
    ctx.call("home")

    # prueba: la jaladera avanzó, y el cajón se detuvo antes que la mano (topó con el mueble = cerrado)
    hs2 = _handles(ctx)
    if not hs2:
        raise SkillFailed("ya no veo la jaladera")
    h2x = max(hs2, key=lambda o: o["area_px"])["handle"]["position"][0]
    pushed = h2x - hx
    overshoot = hand_x - h2x
    js = ctx.call("joint_state").data
    held = {k: js[k]["held"] for k in ("left", "right")}
    if any(held.values()):
        raise SkillFailed(f"una mano sigue sosteniendo algo: {held}")
    if pushed < MIN_PUSHED or overshoot < OVERSHOOT_MIN:
        raise SkillFailed(f"el cajón no quedó cerrado: avanzó {pushed:.3f} m, la mano lo pasó {overshoot:.3f} m")
    return {"hand": hand, "pushed_m": round(pushed, 4), "overshoot_m": round(overshoot, 4),
            "handle_x": round(h2x, 4), "held": held}


def check(before, after, result):
    hands_free = isinstance(result, dict) and not any((result.get("held") or {}).values())
    return after["cajon_abierto_m"][0] < MAX_OPEN_M and before["cajon_abierto_m"][0] >= MAX_OPEN_M and hands_free
