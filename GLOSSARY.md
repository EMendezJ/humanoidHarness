# Glossary

Terms as this project uses them. Use these words in code, issues and docs.

- Robot service: `robot_service.py`, the one process that commands the robot and owns the safety limits.
- Tool: one call that the robot service accepts, such as `pick` or `move_tcp`. High-level tools (`look`,
  `inspect_point`, `find_objects`, `pick`, `place`, `home`, `status`, `grasp_handle`, `pull_until`,
  `push_until`) plan the motion themselves. Low-level tools
  (`joint_state`, `depth`, `move_tcp`, `set_hand`) give direct control, with the same checks. Each tool is
  declared once, in `tool_catalog()` in `robot_service.py`.
- Tool result: what every tool returns. `text` is Spanish for agents, `data` holds the same facts as JSON values
  for controllers and tests, and `images` holds the camera images.
- Reason code: why a tool refused, such as `hand_clearance` or `unreachable`. It is `MotionError.reason`, and the
  `reason` of a `refused` error. The list is `motion.REASONS`.
- Skill: a task step that works on its own, such as "open the lid". A cache of a solved method. Agents run
  skills with the `run_skill` tool. Not the same as the motion primitives.
- Trust state: how far a skill is trusted, from its run log (`docs/adr/0006`). `new` (the agent watches each
  step), `trusted` (2 successful unassisted runs in a row, the agent checks only the end), `broken` (the last
  run failed, the agent repairs it).
- Assisted run: a run in which the agent called `ask_operator`. It does not count toward `trusted`.
- Final check: the agent's check of every task condition in a fresh image after `run_skill`, recorded with
  `confirm_run`. It decides the run together with the skill's own step checks (`ctx.step`).
- Work pose: a fixed position of an object relative to the robot, with room for the arm to move. A skill's
  first step brings the object there (proposed in `docs/adr/0009`).
- Motion primitives: `motion.py`, class `Motion`. The perception, planning and execution behind the tools:
  pixel to 3D point, grasp plan, collision checks, joint trajectory. A tool runs one of them. A refusal is a
  `MotionError` with a reason code.
- Controller: `code/<task>/controller.py`, a compiled skill. Plain Python that calls only service tools, with
  no AI. `run_skill.py` runs and verifies it.
- Agent: the model that chooses tools: Fable in `agent.py`, or an MCP agent such as Claude Code or FreeHand.
- Backend: what the service drives. `sim` (MuJoCo in the service process), `fake` (`robot_real.py` over DDS to
  `fake_g1.py`), `real` (the G1).
- Operator switch: the file `<operator-dir>/armed`. Motions run only while it exists; removing it stops the arms.
- Stop: freeze the arms where they are. Sent by Ctrl+C in the service terminal, the control port, the operator
  switch, or cancelling an MCP tool call.
- TCP: tool center point, the grasp point between the fingers, about 3.5 cm under the palm.
- Pelvis frame: the coordinates of `move_tcp` and `inspect_point`. x forward, y to the robot's left, z up, in
  meters, 0 at the pelvis. The table is usually between z = -0.10 and 0.0.
- Handle: the bar of a drawer or door that `find_objects` reports in an object's `handle`. A hand that closes on it
  with `set_hand fixed: true` holds it, and each straight `move_tcp` then pulls or pushes the drawer or door.
- Grasp: hand orientation family. `arriba` (palm down, over the object) or `lado` (palm to the side, around it).
- Crane, debug mode: the robot hangs and this code commands all joints over `rt/lowcmd`; it cannot balance.
- Motion mode: `rt/arm_sdk`, this code commands the arms only and Unitree's controller balances.
- Workspace box: `motion.WORKSPACE`, the TCP region a motion may reach.
