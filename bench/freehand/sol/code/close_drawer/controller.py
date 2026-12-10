"""Cierra el cajón de cajon_abierto empujando desde su jaladera."""

from run_skill import SkillFailed

HAND = "left"
HANDLE = "jaladera"
SIDES = ("left", "right")
MAX_GAP_M = 0.02
# La escena empieza con 20 cm de apertura; +x recorre la guía hacia el mueble.
START_GAP_M = 0.20
PUSH_STEP_M = 0.04
PUSH_STEPS = 5
# Desplazamientos (x, y, z) desde la jaladera: espera elevada y agarre lateral.
STAGING = (0.030, 0.055, 0.105)
FORWARD_STAGING = (0.045, 0.055, 0.105)
GRIP = (-0.010, 0.035, 0.0)
BACK_GRIP = (-0.015, 0.035, 0.0)
# Holgura local de contacto para acercarse a la jaladera y moverla sin soltar.
CLEAR_RADIUS_M = 0.08
PITCH_DEG = 35
YAW_DEG = 30
# Margen para corroborar el avance por profundidad; el límite del cierre
# se comprueba sin ese margen por recorrido y, en check(), con la verdad.
FACE_NOISE_M = 0.015


def _handle(ctx):
    handles = [obj["handle"] for obj in ctx.objects(HANDLE)
               if obj.get("handle") and obj["handle"]["axis"] == "y"]
    if len(handles) != 1:
        raise SkillFailed("No se detectó una única jaladera horizontal")
    return handles[0]


def _held(ctx):
    hands = ctx.call("status").data["hands"]
    return {side: hands[side]["held"] for side in SIDES}


def _move(ctx, point, *, line=False):
    x, y, z = point
    options = {"mode": "line", "clear_radius": CLEAR_RADIUS_M} if line else {}
    return ctx.call("move_tcp", hand=HAND, x=x, y=y, z=z, grasp="arriba",
                    pitch=PITCH_DEG, yaw=YAW_DEG, **options).data


def main(ctx):
    initial = _handle(ctx)
    if any(held is not None for held in _held(ctx).values()):
        raise SkillFailed("Las dos manos deben estar libres al inicio")
    origin = initial["position"]

    def from_handle(delta):
        return tuple(a + b for a, b in zip(origin, delta))

    travel = 0.0
    ctx.call("set_hand", hand=HAND, position="hook")
    try:
        try:
            _move(ctx, from_handle(STAGING))
        except Exception as exc:
            if getattr(exc, "code", None) != "unreachable":
                raise
            # Evita que la espera quede demasiado cerca del torso.
            _move(ctx, from_handle(FORWARD_STAGING))

        grip = from_handle(GRIP)
        try:
            _move(ctx, grip, line=True)
        except Exception as exc:
            if getattr(exc, "code", None) != "hand_clearance":
                raise
            # Deja un poco más de espacio al frente del cajón.
            grip = from_handle(BACK_GRIP)
            _move(ctx, grip, line=True)

        grasp = ctx.call("set_hand", hand=HAND, position="closed",
                         object=HANDLE, fixed=True).data
        if grasp["contact"] is not True or grasp["held"] != HANDLE:
            raise SkillFailed("No hubo contacto firme con la jaladera")

        x, y, z = grip
        for step in range(1, PUSH_STEPS + 1):
            motion = _move(ctx, (x + step * PUSH_STEP_M, y, z), line=True)
            if not motion["holding"] or motion["moved_m"] < 0:
                raise SkillFailed("El empuje perdió el contacto con la jaladera")
            travel += motion["moved_m"]
    finally:
        ctx.call("set_hand", hand=HAND, position="open")

    ctx.call("home")  # Despeja la cámara antes de volver a medir la jaladera.
    final = _handle(ctx)
    hands = _held(ctx)
    face_travel = final["face_x"] - initial["face_x"]
    gap_estimate = max(0.0, START_GAP_M - travel)
    if gap_estimate >= MAX_GAP_M or face_travel < START_GAP_M - MAX_GAP_M - FACE_NOISE_M:
        raise SkillFailed(f"Cierre insuficiente: recorrido {travel:.3f} m, frente {face_travel:.3f} m")
    if any(held is not None for held in hands.values()):
        raise SkillFailed("Las dos manos deben quedar libres")
    return {"hand": HAND, "empujado_m": round(travel, 4),
            "apertura_estimada_m": round(gap_estimate, 4), "held_final": hands}


def check(before, after, result):
    # El simulador da la apertura real, pero no incluye qué sostiene cada mano.
    return (before["cajon_abierto_m"][0] >= MAX_GAP_M
            and 0 <= after["cajon_abierto_m"][0] < MAX_GAP_M
            and result["held_final"] == {"left": None, "right": None})
