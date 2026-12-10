"""open_drawer: abre el cajón del mueble jalándolo de su jaladera y deja las dos manos libres."""
from run_skill import SkillFailed

MIN_OPEN_M = 0.17        # apertura mínima pedida: con menos no caben los vasos
MAX_OPEN_M = 0.20        # no pedir más: la mano ya no llega más cerca del cuerpo (x=0.203 fue lo probado)
X_MIN = 0.12             # límite del espacio de trabajo de move_tcp en x
PRE_BACK_M = 0.06        # la pre-pose queda 6 cm antes de la jaladera (hacia el robot)...
PRE_UP_M = 0.02          # ...y 2 cm arriba, para entrar en línea recta sin rozar el frente del mueble
CLEAR_RADIUS_M = 0.08    # radio donde la mano puede entrar junto al mueble (como pick)
PULL_YAWS = (60.0, 45.0)  # dedos girados hacia el centro: con yaw 0 o 30 el codo o la muñeca chocan con el torso
PULL_STEP_M = 0.005      # si el jalón completo se rechaza, se acorta de 5 mm en 5 mm
REGRASP_STEP_M = 0.01    # si los dedos cierran en el aire, avanzar 1 cm hacia el mueble y cerrar otra vez
REGRASP_TRIES = 3
CUP_MOVE_TOL_M = 0.02    # check(): los demás objetos no se movieron más que esto
# rechazos vistos en la exploración que se resuelven cambiando la petición
RETRY_REASONS = ("unreachable", "self_collision", "hand_clearance")


def _reason(err):
    """Código del rechazo: el motivo ('unreachable', ...) o, si no viene, el código."""
    return getattr(err, "reason", None) or getattr(err, "code", None)


def _retryable(err):
    return getattr(err, "reason", None) in RETRY_REASONS or getattr(err, "code", None) in RETRY_REASONS


def _find_handle(ctx):
    """El objeto que find_objects reporta con jaladera (cerrado es el mueble; abierto es el cajón)."""
    with_handle = [o for o in ctx.objects("mueble con jaladera") if o.get("handle")]
    if not with_handle:
        return None
    # si hubiera varios, el de la jaladera más larga
    return max(with_handle, key=lambda o: o["handle"].get("length_m", 0.0))["handle"]


def _held(ctx):
    hands = ctx.call("status").data["hands"]
    return {h: hands[h]["held"] for h in ("left", "right")}


def _approach(ctx, hand, hx, hy, hz):
    """Gancho, pre-pose frente a la jaladera y entrada en línea recta. Regresa False si esta mano no puede."""
    ctx.call("set_hand", hand=hand, position="hook")
    try:
        ctx.call("move_tcp", hand=hand, x=hx - PRE_BACK_M, y=hy, z=hz + PRE_UP_M)
        ctx.call("move_tcp", hand=hand, x=hx, y=hy, z=hz, mode="line", clear_radius=CLEAR_RADIUS_M)
    except Exception as err:
        if not _retryable(err):
            raise
        ctx.call("set_hand", hand=hand, position="open")
        ctx.call("home")
        return False
    return True


def _grasp(ctx, hand, hx, hy, hz):
    """Cierra sobre la jaladera; si no hay contacto avanza un poco y repite. Regresa la x donde agarró."""
    x = hx
    for attempt in range(REGRASP_TRIES + 1):
        data = ctx.call("set_hand", hand=hand, position="closed", object="jaladera", fixed=True).data
        if data.get("contact") and data.get("held"):
            return x
        if attempt == REGRASP_TRIES:
            break
        ctx.call("set_hand", hand=hand, position="hook")
        x += REGRASP_STEP_M
        try:
            ctx.call("move_tcp", hand=hand, x=x, y=hy, z=hz, mode="line", clear_radius=CLEAR_RADIUS_M)
        except Exception as err:
            if not _retryable(err):
                raise
            break
    return None


def _pull(ctx, hand, x_grasp, hy, hz, open_m):
    """Jala en línea recta hacia el robot. Prueba el jalón completo y lo acorta si se rechaza."""
    dist = open_m
    last = None
    while dist >= MIN_OPEN_M + PULL_STEP_M - 1e-9:
        x_goal = max(x_grasp - dist, X_MIN)
        for yaw in PULL_YAWS:
            try:
                data = ctx.call("move_tcp", hand=hand, x=x_goal, y=hy, z=hz, yaw=yaw,
                                mode="line", clear_radius=CLEAR_RADIUS_M).data
                return float(data.get("moved_m") or 0.0), yaw
            except Exception as err:
                if not _retryable(err):
                    raise
                last = _reason(err)
        dist -= PULL_STEP_M
    raise SkillFailed(f"no pude jalar la jaladera al menos {MIN_OPEN_M} m (último rechazo: {last})")


def main(ctx, open_m=0.19, hand="auto"):
    open_m = float(open_m)
    if not (MIN_OPEN_M <= open_m <= MAX_OPEN_M):
        raise SkillFailed(f"open_m debe estar entre {MIN_OPEN_M} y {MAX_OPEN_M}")
    if hand not in ("auto", "left", "right"):
        raise SkillFailed("hand debe ser auto, left o right")

    held = _held(ctx)
    if any(held.values()):
        raise SkillFailed(f"las manos deben empezar vacías: {held}")

    handle = _find_handle(ctx)
    if handle is None:
        raise SkillFailed("no veo ningún mueble con jaladera")
    hx, hy, hz = (float(v) for v in handle["position"])

    # la mano del lado de la jaladera primero; la otra como respaldo
    if hand == "auto":
        hands = ("right", "left") if hy <= 0 else ("left", "right")
    else:
        hands = (hand,)

    used = None
    for h in hands:
        if _approach(ctx, h, hx, hy, hz):
            used = h
            break
    if used is None:
        raise SkillFailed("ninguna mano alcanza la jaladera")

    x_grasp = _grasp(ctx, used, hx, hy, hz)
    if x_grasp is None:
        ctx.call("set_hand", hand=used, position="open")
        ctx.call("home")
        raise SkillFailed("los dedos no hicieron contacto con la jaladera")

    try:
        moved, yaw = _pull(ctx, used, x_grasp, hy, hz, open_m)
    finally:
        # pase lo que pase, soltar la jaladera y dejar los brazos en espera
        ctx.call("set_hand", hand=used, position="open")
        ctx.call("home")

    # prueba de éxito con herramientas: manos vacías y jaladera al menos 17 cm más cerca
    held = _held(ctx)
    if any(held.values()):
        raise SkillFailed(f"una mano quedó ocupada: {held}")
    after = _find_handle(ctx)
    if after is None:
        raise SkillFailed("después de jalar ya no veo la jaladera")
    opened = hx - float(after["position"][0])
    if opened < MIN_OPEN_M:
        raise SkillFailed(f"el cajón abrió {opened:.3f} m, menos de {MIN_OPEN_M} m (la mano jaló {moved:.3f} m)")

    return {"hand": used, "pull_yaw": yaw, "pulled_m": round(moved, 4), "opened_m": round(opened, 4),
            "handle_before": [round(hx, 4), round(hy, 4), round(hz, 4)],
            "handle_after": [round(float(v), 4) for v in after["position"]],
            "held": held}


def check(before, after, result):
    opened = max(abs(float(v)) for v in after["cajon_abierto_m"])
    if opened < MIN_OPEN_M:
        return False
    for name, pos in before.items():
        if name in ("jaladera", "cajon_abierto_m"):
            continue
        moved = sum((float(a) - float(b)) ** 2 for a, b in zip(after[name], pos)) ** 0.5
        if moved > CUP_MOVE_TOL_M:
            return False
    held = (result or {}).get("held") or {}
    return held.get("left") is None and held.get("right") is None and set(held) == {"left", "right"}
