from run_skill import SkillFailed


FULL_TRAVEL = 0.200  # m de carrera desde el inicio totalmente abierto de esta escena
CLOSED_LIMIT = 0.020  # m, umbral estricto tras soltar la jaladera
SIDE_ENTRY = 0.120  # m desde el centro de la barra hacia el lado del brazo
ENTRY_LIFT = 0.060  # m sobre la barra para aproximarse sin cruzar el torso
FRONT_GAP = 0.002  # m por delante del eje de la barra
TIP_INSET = 0.003  # m hacia dentro desde el extremo de la barra
RADIUS = 0.080  # m de radio de aproximación/contacto local
PUSHES = (0.070, 0.140, 0.198)  # m acumulados hacia el fondo desde el agarre


def bar(ctx):
    bars = [o['handle'] for o in ctx.objects('jaladera') if o.get('handle')]
    if len(bars) != 1 or bars[0]['axis'] != 'y':
        raise SkillFailed('se necesita una sola jaladera horizontal visible')
    return bars[0]


def held(ctx):
    hands = ctx.call('status').data['hands']
    return {h: hands[h]['held'] for h in ('left', 'right')}


def main(ctx):
    handle = bar(ctx)
    x, y, z = handle['position']
    if any(v is not None for v in held(ctx).values()):
        raise SkillFailed('la tarea empieza con las dos manos libres')
    hand, side = ('right', -1) if y <= 0 else ('left', 1)

    def move(tx, ty, tz, yaw):
        return ctx.call('move_tcp', hand=hand, x=tx, y=ty, z=tz, yaw=yaw,
                        grasp='arriba', mode='line', clear_radius=RADIUS).data

    ctx.call('set_hand', hand=hand, position='hook')
    move(x, y + side * SIDE_ENTRY, z + ENTRY_LIFT, 50)
    tip = handle['length_m'] / 2
    gx, gy, yaw = x - FRONT_GAP, y + side * (tip - TIP_INSET), 40
    try:
        move(gx, gy, z, yaw)
    except Exception as err:
        if 'self_collision' not in (getattr(err, 'reason', None), getattr(err, 'code', None)):
            raise
        # Si el hombro se acerca al torso, usar el extremo y girar menos la mano.
        gx, gy, yaw = x, y + side * tip, 30
        move(gx, gy, z, yaw)
    grip = ctx.call('set_hand', hand=hand, position='closed', object='jaladera', fixed=True).data
    if not grip['contact'] or grip['held'] != 'jaladera':
        raise SkillFailed('no se confirmó el agarre de la jaladera')

    for push in PUSHES:
        if not move(gx + push, gy, z, yaw)['holding']:
            raise SkillFailed('se perdió la jaladera durante el empuje')
    ctx.call('set_hand', hand=hand, position='open')
    ctx.call('home')
    # Con las manos retiradas, medir el recorrido de la barra, no el del TCP.
    advance = bar(ctx)['position'][0] - x
    remaining = max(0.0, FULL_TRAVEL - advance)
    final_held = held(ctx)
    if remaining >= CLOSED_LIMIT or any(v is not None for v in final_held.values()):
        raise SkillFailed(f'apertura estimada {remaining:.4f} m; manos: {final_held}')
    return {'hand': hand, 'opening_estimate_m': remaining, 'held': final_held}


def check(before, after, result):
    # La corredera se mide con verdad del simulador; las manos, con status final.
    return (before['cajon_abierto_m'][0] >= CLOSED_LIMIT
            and 0 <= after['cajon_abierto_m'][0] < CLOSED_LIMIT
            and result['held'] == {'left': None, 'right': None})
