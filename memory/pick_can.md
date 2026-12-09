# pick_can: exploration notes

Scene `lata_vaso`, seed 0, depth shift 8 px.

## Run 1: worked
1. `find_objects(text="lata verde")`: 2 objects. The green can (id 2) has `match: true`, position
   (0.354, -0.186), reachable `left: false, right: true`. The red can is reachable by the left hand only.
2. `pick(x=570, y=306, object="lata verde", hand="right", grasp="arriba")`: contact true, fingers 0.55,
   `held: true`, lifted 10 cm. `hands.right.held` is "lata verde".

## Refusals
None in this run. Not explored: the can on the left side, the `lado` grasp, `lata_caja`. The controller
tries the other grasp after `hand_clearance`, `unreachable` or `too_low_for_side`.
