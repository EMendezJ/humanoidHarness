from run_skill import SkillFailed


MIN_OPEN = 0.17  # m, mínimo requerido después de soltar
STANDOFF = 0.055  # m delante de la barra para recoger los dedos
ENTRY_SIDE = 0.032  # m hacia el extremo del lado de la mano
ENTRY_EXTRA = 0.015  # m de separación adicional si se rechaza la entrada
# (separación frontal, distancia al centro sobre la barra), en metros.
# El primer punto deja sitio para la palma. El segundo acorta el alcance;
# el tercero acerca los dedos si el cierre anterior no encontró contacto.
GRIP_POINTS = ((0.016, 0.038), (0.022, 0.042), (0.010, 0.032))
RADIUS = 0.08  # m de zona de contacto local para entrar y jalar en línea
PULLS = (0.06, 0.12, 0.19)  # m acumulados, con margen para error de pose


def handle_position(ctx):
    bars = [o['handle'] for o in ctx.objects('jaladera') if o.get('handle')]
    if len(bars) != 1 or bars[0]['axis'] != 'y':
        raise SkillFailed('se necesita una sola jaladera horizontal visible')
    return bars[0]['position']


def free(hands):
    return all(hands[h]['held'] is None for h in ('left', 'right'))


def main(ctx):
    x, y, z = handle_position(ctx)
    if not free(ctx.call('status').data['hands']):
        raise SkillFailed('ambas manos deben empezar libres')
    hand, sign = ('right', -1) if y <= 0 else ('left', 1)

    def move(tx, ty, yaw):
        return ctx.call('move_tcp', hand=hand, x=tx, y=ty, z=z, grasp='arriba',
                        yaw=yaw, mode='line', clear_radius=RADIUS).data

    def approach(tx, ty, yaw):
        try:
            move(tx, ty, yaw)
            return True
        except Exception as err:
            known = ('hand_clearance', 'unreachable')
            if (getattr(err, 'code', None) not in known
                    and getattr(err, 'reason', None) not in known):
                raise
            return False  # el robot rechazó la pose: probar otro punto

    ctx.call('set_hand', hand=hand, position='hook')
    entry_y = y + sign * ENTRY_SIDE
    if not approach(x - STANDOFF, entry_y, 50):
        move(x - STANDOFF - ENTRY_EXTRA, entry_y, 50)
    ctx.call('set_hand', hand=hand, position='closed')  # compacta, aún sin sujetar

    for front, side in GRIP_POINTS:
        gx, gy = x - front, y + sign * side
        if not approach(gx, gy, 60):
            continue
        # Debe haber recorrido de cierre: rearmar el gancho en el punto.
        ctx.call('set_hand', hand=hand, position='hook')
        grip = ctx.call('set_hand', hand=hand, position='closed',
                        object='jaladera', fixed=True).data
        if grip['contact'] and grip['held'] == 'jaladera':
            break
    else:
        raise SkillFailed('no se pudo sujetar la jaladera')

    for pull in PULLS:
        if not move(gx - pull, gy, 60)['holding']:
            raise SkillFailed('se perdió el agarre durante el tirón')
    ctx.call('set_hand', hand=hand, position='open')
    ctx.call('home')
    opened = x - handle_position(ctx)[0]
    hands = ctx.call('status').data['hands']
    if opened < MIN_OPEN or not free(hands):
        raise SkillFailed(f'apertura observada {opened:.3f} m; manos: {hands}')
    return {'hand': hand, 'opening_m': opened,
            'held': {h: hands[h]['held'] for h in ('left', 'right')}}


def check(before, after, result):
    # El simulador expone el recorrido de la corredera, pero no las manos en
    # esta escena: para éstas conservamos la lectura final de status().
    return (after['cajon_abierto_m'][0] >= MIN_OPEN
            and before['jaladera'][0] - after['jaladera'][0] >= MIN_OPEN
            and result['held'] == {'left': None, 'right': None})
