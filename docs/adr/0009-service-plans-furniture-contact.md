# 0009: The service plans contact with furniture, and skills start from a work pose

Date: 2026-12-09. Status: proposed (Pedro). EMendezJ reviews before anything is built.

## Context

The drawer skills break when the furniture or the robot is a few centimeters from where the agent explored.
The evidence from 2026-12-09:

- `cerrar_cajon` (FreeHand Sol, store_cups) passed 0 of 3 hidden seeds. The seeds move the unit up to 3 cm
  sideways and add 8 px of depth error (about 1 cm).
- `find_objects` placed the center of a handle on one of its two posts, about 4 cm from the true center. The
  camera sees the posts better than the bar, and the code took the median of the points. Sol's skill gripped
  5 cm to one side of the reported center, which compensated for this error in its own scene only. The handle
  center is now the midpoint of its extent (error under 1 cm). With that fix and three robustness rules in the
  guide, a hand-corrected `cerrar_cajon` passes 2 of 3 hidden seeds.
- The seed that still fails is a reach problem. The drawer is open 20 cm, so the handle is about 0.20 m in front
  of the pelvis. The service refuses the calibrated wrist angle there. Another angle reaches, but then the
  fingers land in a different place and miss the bar.
- Claude Code with Opus did not compile `close_drawer` at all. It made about 70 `move_tcp` attempts in 452 s,
  with an estimated cost of $1.92, and never held the handle.

The cause is the same in each case. The README rule is that the agent decides what to do and local code decides
how to move. `pick` follows that rule: the agent points at a pixel, and the service plans the whole grasp. The
drawer skills do not follow it. The agent calibrates the grasp by hand with `move_tcp`: offsets in centimeters,
fixed wrist angles, and waypoints. That geometry is found by trial and error, and the skill freezes it. So it
fails when anything changes by a few centimeters, and finding it costs many model calls.

## Decision

1. Furniture contact is a service tool, like `pick`. New high-level tools take a handle or a face from
   `find_objects` data and plan the motion themselves:
   - `grasp_handle`: searches candidate hand poses with the IK, the collision checks and the Revo2 hand model,
     takes the first pose whose fingers close around the bar, and makes sure that the fingers touch it.
   - `push_until` and `pull_until`: move a held handle, or the palm against a face, along the furniture's
     axis for a distance, and report the distance that the furniture moved.
   `move_tcp` and `set_hand` stay for motions that no tool covers yet. They keep the same checks.
2. A skill chooses the contact that tolerates the most error. To close a drawer, the palm on its front (about
   30 cm wide) tolerates more error than a hook on its bar (1.2 cm). The guide tells the agent to prefer the
   tolerant contact when the task allows it.
3. A skill starts from a work pose: a fixed position of the object relative to the robot, chosen so that the
   arm has room to move, for example the handle 0.30 m ahead and centered. The first step of a skill brings
   the object to the work pose, and its start check skips the step when the object is already there. How the
   robot gets there depends on the stage:
   - Sim, on the crane: a sim-only tool, `mover_base`, moves the robot a bounded distance on the table plane.
   - Real G1, on the crane: the skill asks the operator with `ask_operator` to move the table or the crane by
     a measured offset. The 3-DOF waist is a candidate to evaluate, because debug mode commands all 29 joints.
   - After the crane (laundry stage 3, ADR 0004): the locomotion controller walks to the work pose.

## Why

- The agent is good at deciding what to do and bad at calibrating geometry by trial and error. A planner in the
  service searches many poses in milliseconds, and it computes where the fingers land for each one.
- A tool that plans its own motion works at every robot position, so a skill made of these tools does not
  freeze the geometry of one scene.
- Even with walking, the robot stops a few centimeters from its target. The planner (decision 1) absorbs those
  centimeters. The work pose (decision 3) keeps the variation small enough for the planner to work near the
  arm's comfortable region. Both are needed.
- The service tools do not depend on how the robot reaches the work pose. So the change from the crane to
  walking replaces only the first step, as ADR 0004 requires.
- Skills become shorter and cheaper to compile: a few calls such as "take the handle, pull 18 cm, let go",
  instead of dozens of `move_tcp` attempts.

## Consequences

- Drawer skills compiled before this change are recompiled. Their offsets were tuned against the old handle
  center, so they now fail.
- The robustness rules added to `sandbox/AGENTS.md` and `docs/agents/compile-skill.md` on 2026-12-09 change:
  the grip margin and the second measurement move into `grasp_handle`, and the rule about wrist angles goes
  away.
- The `close_drawer` benchmark prompt says "empujándolo con su jaladera". It changes to state only the end
  condition, so that the agent can choose the tolerant contact.
- `mover_base` exists only in sim. On the real robot the same step is an `ask_operator` request until a
  control layer can move the base.
- Estimate: decisions 1 and 2 take about 2 to 3 days, with `selftest_drawer.py` extended to use the new
  tools. Decision 3 in sim takes about 1 day. The waist evaluation is a separate task.

## Open questions

- Which waist motions are safe on the crane, and how the collision model includes them.
- How the agent picks the work pose for a new object. `find_objects` already reports whether each hand reaches
  an object and how many centimeters it lacks. That report is a possible starting point.
