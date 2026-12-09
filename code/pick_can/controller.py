from run_skill import SkillFailed
from robot_service import ToolError


def main(ctx, color="verde"):
    objs = [o for o in ctx.objects(color) if o["match"]]
    if not objs:
        raise SkillFailed(f"no hay objeto {color}")
    # Only a hand that can reach the object; the first object in find_objects order.
    options = [(o, h) for o in objs for h in ("right", "left") if o["reachable"][h]]
    if not options:
        raise SkillFailed(f"ninguna mano alcanza el objeto {color}")
    obj, hand = options[0]
    name = f"lata {color}"
    last = None
    for grasp in ("arriba", "lado"):
        try:
            r = ctx.call("pick", x=obj["pixel"][0], y=obj["pixel"][1], object=name, hand=hand, grasp=grasp)
        except ToolError as e:
            if getattr(e, "reason", None) in ("hand_clearance", "unreachable", "too_low_for_side"):
                last = e
                continue
            raise
        if r.data.get("held"):
            break
        last = SkillFailed(f"el agarre {grasp} no sostiene el objeto")
    else:
        raise SkillFailed(f"no se pudo agarrar: {last}")
    if not ctx.call("status").data["hands"][hand]["held"]:
        raise SkillFailed(f"la mano {hand} no sostiene nada al final")
    return {"hand": hand, "grasp": grasp}


def check(before, after, result):
    return after["lata_verde"][2] > before["lata_verde"][2] + 0.05
