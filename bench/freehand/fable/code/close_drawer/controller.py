"""close_drawer: cierra el cajón abierto del mueble empujándolo con su jaladera y deja las dos manos libres.

Idea: find_objects no dice cuánto está abierto el cajón, así que se trabaja por rondas. En cada ronda la mano
agarra la jaladera, la empuja hacia el mueble, la suelta y vuelve a la pose de espera; después find_objects
mide cuánto avanzó la jaladera. El cajón está cerrado cuando un empujón ya no la hace avanzar: está en su tope.
"""
from run_skill import SkillFailed

CLOSED_TOL_M = 0.02       # la tarea: el cajón queda abierto menos de 2 cm
X_MAX = 0.45              # límite del espacio de trabajo de move_tcp en x
CLEAR_RADIUS_M = 0.08     # radio donde la mano puede entrar junto al mueble (como pick)

# Entrada a la jaladera. Por detrás: pre-pose 6 cm antes (hacia el robot) y 2 cm arriba, y entrada en línea.
PRE_BACK_M = 0.06
PRE_UP_M = 0.02
# Desde arriba: pre-pose 10 cm arriba de la jaladera y bajada en línea. Hace falta cuando la jaladera queda
# cerca del cuerpo: ahí la pre-pose de atrás choca con el torso (self_collision con la pre-pose en x=0.142).
ABOVE_UP_M = 0.10
NEAR_PRE_X_M = 0.25       # con la pre-pose de atrás más cerca que esto se prueba primero desde arriba
                          # (rechazada en x=0.142; aceptada en x=0.304 y más lejos)
# (modo, yaw) en orden de prueba. Cerca: yaw 45 o 60 (con menos, el codo choca con el torso).
# Lejos: yaw 0 (con yaw 45 la entrada a la jaladera cerrada dio hand_clearance).
PLANS_NEAR = (("above", 45.0), ("above", 60.0), ("behind", 0.0))
PLANS_FAR = (("behind", 0.0), ("behind", 45.0), ("above", 45.0))

REGRASP_STEP_M = 0.01     # si los dedos cierran en el aire, avanzar 1 cm hacia el mueble y cerrar otra vez
REGRASP_TRIES = 2

# Empujón. Si el cajón se ve separado del mueble (abierto ~3 cm o más) se empuja lejos; si ya se ven como una
# sola pieza (abierto menos de ~3 cm, o cerrado) solo se da un empujón corto de prueba.
PUSH_FAR_M = 0.22         # empujón largo: 20 cm de cajón abierto más margen; el cajón se queda en su tope
PUSH_PROBE_M = 0.02       # empujón de prueba contra el tope
PUSH_STEP_M = 0.005       # tras `unreachable` el empujón se acorta de 5 mm en 5 mm
MIN_PUSH_M = 0.01         # un empujón más corto que esto no prueba nada
PUSH_YAWS = (45.0, 30.0, 15.0, 0.0)  # alcance probado en x: yaw 45 ~0.405, yaw 0 y 30 ~0.42, yaw 15 ~0.43
SAME_FURNITURE_Y_M = 0.05  # el mueble está detrás del cajón si su centro queda a menos de 5 cm en y
STOP_TOL_M = 0.005        # la jaladera avanzó menos que esto con un empujón: el cajón está en su tope
MAX_ROUNDS = 4
CUP_MOVE_TOL_M = 0.02     # check(): los demás objetos no se movieron más que esto

# rechazos vistos en la exploración que se resuelven cambiando la petición
RETRY_REASONS = ("unreachable", "self_collision", "hand_clearance")


def _reason(err):
    """Motivo del rechazo ('unreachable', ...) o, si no viene, el código."""
    return getattr(err, "reason", None) or getattr(err, "code", None)


def _retryable(err):
    return getattr(err, "reason", None) in RETRY_REASONS or getattr(err, "code", None) in RETRY_REASONS


def _see(ctx):
    """Regresa (jaladera, separado): la jaladera que ve find_objects y si el cajón se ve separado del mueble."""
    objs = ctx.objects("mueble con jaladera")
    with_handle = [o for o in objs if o.get("handle")]
    if not with_handle:
        return None, False
    # si hubiera varios, el de la jaladera más larga
    owner = max(with_handle, key=lambda o: o["handle"].get("length_m", 0.0))
    ox, oy = float(owner["position"][0]), float(owner["position"][1])
    # con el cajón abierto find_objects parte el mueble en dos: el cajón (con jaladera) y, detrás, el cuerpo
    split = any(o is not owner and not o.get("handle")
                and abs(float(o["position"][1]) - oy) < SAME_FURNITURE_Y_M
                and float(o["position"][0]) > ox
                for o in objs)
    return owner["handle"], split


def _held(ctx):
    hands = ctx.call("status").data["hands"]
    return {h: hands[h]["held"] for h in ("left", "right")}


def _approach(ctx, hand, hx, hy, hz):
    """Dedos en gancho, pre-pose y entrada en línea a la jaladera. Regresa (modo, yaw) o None si no pudo."""
    plans = PLANS_NEAR if hx - PRE_BACK_M < NEAR_PRE_X_M else PLANS_FAR
    for mode, yaw in plans:
        # gancho antes de cada intento: home deja los dedos abiertos, y con los dedos estirados la mano no cabe
        ctx.call("set_hand", hand=hand, position="hook")
        if mode == "above":
            pre = (hx, hy, hz + ABOVE_UP_M)
        else:
            pre = (hx - PRE_BACK_M, hy, hz + PRE_UP_M)
        try:
            ctx.call("move_tcp", hand=hand, x=pre[0], y=pre[1], z=pre[2], yaw=yaw)
            ctx.call("move_tcp", hand=hand, x=hx, y=hy, z=hz, yaw=yaw, mode="line", clear_radius=CLEAR_RADIUS_M)
            return mode, yaw
        except Exception as err:
            if not _retryable(err):
                raise
            # tras un rechazo no se sigue la secuencia: a la pose de espera (abre los dedos) y al siguiente plan
            ctx.call("home")
    return None


def _grasp(ctx, hand, hx, hy, hz, yaw):
    """Cierra sobre la jaladera; si no hay contacto avanza un poco y repite. Regresa la x donde agarró."""
    x = hx
    for attempt in range(REGRASP_TRIES + 1):
        data = ctx.call("set_hand", hand=hand, position="closed", object="jaladera", fixed=True).data
        if data.get("contact") and data.get("held"):
            return x
        ctx.call("set_hand", hand=hand, position="hook")
        if attempt == REGRASP_TRIES:
            break
        x += REGRASP_STEP_M
        try:
            ctx.call("move_tcp", hand=hand, x=x, y=hy, z=hz, yaw=yaw, mode="line", clear_radius=CLEAR_RADIUS_M)
        except Exception as err:
            if not _retryable(err):
                raise
            break
    return None


def _push(ctx, hand, x_grasp, hy, hz, first_yaw, push_m):
    """Empuja la jaladera en línea recta hacia el mueble. Regresa (lo que viajó la mano, yaw).

    `unreachable` depende del destino: se acorta el empujón. `self_collision` y `hand_clearance` dependen del
    giro de la mano: ese yaw se descarta para este empujón.
    """
    yaws = [first_yaw] + [y for y in PUSH_YAWS if y != first_yaw]
    dist = min(push_m, X_MAX - x_grasp)
    last = None
    while dist >= MIN_PUSH_M - 1e-9 and yaws:
        for yaw in list(yaws):
            try:
                data = ctx.call("move_tcp", hand=hand, x=x_grasp + dist, y=hy, z=hz, yaw=yaw,
                                mode="line", clear_radius=CLEAR_RADIUS_M).data
                return float(data.get("moved_m") or 0.0), yaw
            except Exception as err:
                if not _retryable(err):
                    raise
                last = _reason(err)
                if last != "unreachable":
                    yaws.remove(yaw)
        dist -= PUSH_STEP_M
    raise SkillFailed(f"no pude empujar la jaladera al menos {MIN_PUSH_M} m (último rechazo: {last})")


def _round(ctx, hands, handle, push_m):
    """Una ronda: agarrar la jaladera, empujarla, soltarla y volver a la pose de espera."""
    hx, hy, hz = (float(v) for v in handle["position"])
    used = plan = None
    for h in hands:
        plan = _approach(ctx, h, hx, hy, hz)
        if plan:
            used = h
            break
    if used is None:
        raise SkillFailed("ninguna mano alcanza la jaladera")
    mode, yaw = plan
    try:
        x_grasp = _grasp(ctx, used, hx, hy, hz, yaw)
        if x_grasp is None:
            raise SkillFailed("los dedos no hicieron contacto con la jaladera")
        moved, push_yaw = _push(ctx, used, x_grasp, hy, hz, yaw, push_m)
    finally:
        # pase lo que pase, soltar la jaladera y dejar los brazos en espera
        ctx.call("set_hand", hand=used, position="open")
        ctx.call("home")
    return {"hand": used, "approach": mode, "approach_yaw": yaw, "push_yaw": push_yaw,
            "pushed_m": round(moved, 4)}


def main(ctx, hand="auto"):
    if hand not in ("auto", "left", "right"):
        raise SkillFailed("hand debe ser auto, left o right")

    held = _held(ctx)
    if any(held.values()):
        raise SkillFailed(f"las manos deben empezar vacías: {held}")

    handle, split = _see(ctx)
    if handle is None:
        raise SkillFailed("no veo ningún mueble con jaladera")
    first = [round(float(v), 4) for v in handle["position"]]

    # la mano del lado de la jaladera primero; la otra como respaldo
    if hand == "auto":
        hands = ("right", "left") if first[1] <= 0 else ("left", "right")
    else:
        hands = (hand,)

    rounds = []
    closed = False
    for _ in range(MAX_ROUNDS):
        x_before = float(handle["position"][0])
        info = _round(ctx, hands, handle, PUSH_FAR_M if split else PUSH_PROBE_M)
        handle, split = _see(ctx)
        if handle is None:
            raise SkillFailed("después de empujar ya no veo la jaladera")
        info["advanced_m"] = round(float(handle["position"][0]) - x_before, 4)
        rounds.append(info)
        # prueba de éxito con herramientas: la mano empujó la jaladera y ya no avanzó -> el cajón está en su tope
        if info["advanced_m"] < STOP_TOL_M:
            closed = True
            break

    held = _held(ctx)
    if any(held.values()):
        raise SkillFailed(f"una mano quedó ocupada: {held}")
    if not closed:
        raise SkillFailed(f"la jaladera sigue avanzando después de {MAX_ROUNDS} empujones: {rounds}")

    last = [round(float(v), 4) for v in handle["position"]]
    return {"hand": rounds[-1]["hand"], "rounds": rounds, "handle_before": first, "handle_after": last,
            "advanced_m": round(last[0] - first[0], 4), "held": held}


def check(before, after, result):
    if max(abs(float(v)) for v in after["cajon_abierto_m"]) >= CLOSED_TOL_M:
        return False
    for name, pos in before.items():
        if name in ("jaladera", "cajon_abierto_m"):
            continue
        moved = sum((float(a) - float(b)) ** 2 for a, b in zip(after[name], pos)) ** 0.5
        if moved > CUP_MOVE_TOL_M:
            return False
    held = (result or {}).get("held") or {}
    return held.get("left") is None and held.get("right") is None and set(held) == {"left", "right"}
