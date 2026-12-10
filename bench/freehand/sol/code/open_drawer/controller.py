"""Abre el cajón de la escena cajon desde su posición cerrada."""

from run_skill import SkillFailed

MIN_OPEN_M = 0.17
HAND = "left"
HANDLE = "jaladera"
# Desplazamientos (x, y, z) desde la jaladera: punto de espera y contacto.
STAGING = (-0.080, 0.055, 0.095)
WIDE_STAGING = (-0.100, 0.065, 0.105)
GRIP = (0.0, 0.020, 0.0)
NEAR_GRIP = (-0.010, 0.020, 0.0)
# La holgura permite acercar el gancho a la jaladera sin acercarse al mueble con los dedos extendidos.
CLEAR_RADIUS_M = 0.08
PITCH_DEG = 35
# El jalón nominal de 19 cm da margen a los 17 cm requeridos; al final se gira la muñeca.
PULL_PLAN = ((0.05, 0), (0.05, 0), (0.03, 30), (0.03, 30), (0.03, 30))
PULL_YAW_DEG = 30


def _move(ctx, point, *, line=False, yaw=0):
    x, y, z = point
    options = {"mode": "line", "clear_radius": CLEAR_RADIUS_M} if line else {}
    return ctx.call("move_tcp", hand=HAND, x=x, y=y, z=z, grasp="arriba",
                    pitch=PITCH_DEG, yaw=yaw, **options).data


def _free_hands(ctx):
    hands = ctx.call("status").data["hands"]
    return {side: hands[side]["held"] for side in ("left", "right")}


def _pull(ctx, target, distance, yaw):
    try:
        steps = [_move(ctx, target, line=True, yaw=yaw)]
    except Exception as exc:
        if getattr(exc, "code", None) not in {"self_collision", "unreachable"}:
            raise
        # Reintenta con dos tramos más cortos, manteniendo el eje de la guía.
        x, y, z = target
        intermediate = (x + distance / 2, y, z)
        steps = [_move(ctx, intermediate, line=True, yaw=PULL_YAW_DEG),
                 _move(ctx, target, line=True, yaw=PULL_YAW_DEG)]
    if not all(step["holding"] and step["moved_m"] > 0 for step in steps):
        raise SkillFailed("El jalón no avanzó con la jaladera sujeta")
    return sum(step["moved_m"] for step in steps)


def main(ctx):
    handles = [obj["handle"] for obj in ctx.objects(HANDLE)
               if obj.get("handle") and obj["handle"]["axis"] == "y"]
    if len(handles) != 1:
        raise SkillFailed("Se necesita un mueble con una única jaladera horizontal")
    origin = handles[0]["position"]

    def offset(delta):
        return tuple(a + b for a, b in zip(origin, delta))

    if any(held is not None for held in _free_hands(ctx).values()):
        raise SkillFailed("Las dos manos deben estar libres al inicio")
    ctx.call("set_hand", hand=HAND, position="open")
    try:
        _move(ctx, offset(STAGING))
    except Exception as exc:
        if getattr(exc, "code", None) not in {"hand_clearance", "self_collision", "unreachable"}:
            raise
        _move(ctx, offset(WIDE_STAGING))

    ctx.call("set_hand", hand=HAND, position="hook")
    grip = offset(GRIP)
    try:
        _move(ctx, grip, line=True)
    except Exception as exc:
        if getattr(exc, "code", None) not in {"hand_clearance", "unreachable"}:
            raise
        grip = offset(NEAR_GRIP)
        _move(ctx, grip, line=True)

    grasp = ctx.call("set_hand", hand=HAND, position="closed", object=HANDLE, fixed=True).data
    pulled = 0.0
    try:
        if grasp["contact"] is not True or grasp["held"] != HANDLE:
            raise SkillFailed("No hubo agarre en la jaladera")
        x, y, z = grip
        for distance, yaw in PULL_PLAN:
            x -= distance
            pulled += _pull(ctx, (x, y, z), distance, yaw)
    finally:
        ctx.call("set_hand", hand=HAND, position="open")

    # Con el cajón abierto, el detector puede dejar de ver la jaladera.
    # Se usa el avance reportado durante el jalón y se consulta status después de soltar.
    hands = _free_hands(ctx)
    if pulled < MIN_OPEN_M or any(held is not None for held in hands.values()):
        raise SkillFailed(f"Apertura o liberación insuficiente: {pulled:.3f} m, manos {hands}")
    return {"hand": HAND, "jalado_m": round(pulled, 4), "held_final": hands}


def check(before, after, result):
    # La verdad de la escena da la apertura en el primer componente; no incluye las manos.
    return (after["cajon_abierto_m"][0] >= MIN_OPEN_M
            and result["held_final"] == {"left": None, "right": None})
