# Roadmap

The order of work for humanoidHarness. Each task has a completion criterion: the task is done only when that
criterion is met and checked. GitHub issues track the state of each task; this file sets the order and says why.

Updated: 2026-12-09.

## Goal: the laundry proof

The project is complete when the robot does a laundry task that mixes the two kinds of steps:

1. A trusted skill opens the machine door.
2. The agent moves the clothes from a basket into the machine, one item at a time, looking at the camera.
3. A trusted skill closes the door and presses the start button.

This tests the core claim: compiled skills handle the steps that never change, the agent handles the steps
that change every time, and the agent calls skills as tools inside one task.

### Why this goal

The owner's reasoning, recorded so later work keeps it:

- An agent alone pays model cost on every run and can choose differently each time. A program alone cannot
  handle a new task or a changed scene. Mixing them gives a robot that learns a task once and then repeats the
  fixed parts at zero AI cost.
- The logic and reasoning must work before the robot moves on its own. So the robot stays on the crane, where
  it cannot fall and its reach is small, until the agent, the skills and the service are proven.
- The robot service is the seam between the logic and the control. Agents and skills call tools such as
  `move_tcp` and `set_hand` and never see how the robot keeps its balance. Later, the control layer under the
  service can change (walking, crouching, balance) while the agent, the skills and the tools stay the same.

### Stages

- Stage 1, sim on the crane. A box with a hinged lid stands in for the machine, with a big button and a
  basket. The cloth starts as a small rigid sock, then MuJoCo cloth (flex). Done when the full sequence works
  5 times in a row with no human help.
- Stage 2, real G1 on the crane, with the same box, button and a sock or a hand towel. Starts after the first
  real pick (task 3.6). Done when the full sequence works 3 times in a row with the operator only watching.
- Stage 3, real G1 off the crane with a real washing machine. Only the control layer changes: `rt/arm_sdk`
  motion mode or a whole-body controller, to walk, crouch and balance. This is a separate project, about as
  large as stages 1 and 2 together, because it depends on the G1's balance control (Unitree issue #146).

Stages 1 and 2 are in scope for this repo. Stage 3 starts as its own project after stage 2.

Known risks: cloth is an open research problem, in sim and on the real robot, which is why the rigid sock
comes first. Nobody has measured whether the Revo2 grip is strong enough for a real door latch.

## Done

- Fake G1 over DDS (`fake_g1.py`, `selftest_dds.py`): the real-robot code runs against the simulator.
- Calibration error tolerance (`selftest_errors.py`): depth-to-color registration must stay under 8 px (about
  1 cm), camera pitch under 1 degree.
- 3.1 Robot service (`robot_service.py`, `service_client.py`, `selftest_service.py`), commit `13b68c3`.
- 3.2 MCP server and low-level tools (`robot_mcp.py`; `joint_state`, `depth`, `move_tcp`, `set_hand`), commits
  `13ea86c` and `699787d`. Claude Code put a can in the tray through MCP in sim.

## Next, in order

### First real pick (lab day)

Issue #1.

The biggest risk in the project: no part of the robot layer has run on the real G1 yet. Follow README, "Robot
real (WIP)", with `agent.py --service` and one arm. Before it, test the hand alone: with
`check_real.py hand --side left`, close the real hand on a can placed at the tool point, and watch whether the
can stays in the hand. The simulated Revo2 pushes the can out toward the wrist; this test says whether the
model or the closing sequence is wrong.

Done when: one can picked and placed on the real G1, with each attempt and failure cause written down.

### 3.3 Memory and verified skills (about 2 days)

Issue #2.

1. Read HomeBody's skill and memory design (Stanford-TML/homebody), about 2 hours. Write down what fits the
   Revo2 and a robot on a crane, what does not, and how HomeBody gives SAM2 its start point without an agent.
2. Add the service tool `find_objects(text)`. A controller has no AI, so it cannot point at a pixel the way the
   agent does. The tool returns each match with its pixel, mask and 3D position. `segment.py` already runs
   SAM2, but SAM2 needs a start point. Choose one way after reading HomeBody: a text-prompted detector gives a
   box and SAM2 cuts the mask from it (handles new objects, adds a model), or SAM2 in automatic mode plus
   color, size and height rules (no new model, breaks when the scene changes a lot). Measure the time per call
   on the laptop GPU and on the Jetson CPU (SAM2 takes about 4 s per mask there).
   Done when: it finds every object in the four sim scenes with objects (`lata_vaso`, `cilindro_azul`,
   `recoger_mesa`, `lata_caja`), with the 3D position less than 2 cm from the true position.
   Status: built with the method in `docs/homebody-notes.md`. Depth points 2.5 cm or more above the table are
   grouped on a 1 cm grid, and each group's central pixel is the SAM2 start point. Without SAM2 the group is the
   mask. `selftest_find.py --seeds 3` passes 55/55 both ways. Depth only: error 0.3 to 0.9 cm, about 0.25 s per
   call. With SAM2 on the laptop GPU (RTX 5060, `.venv-seg` in `vanttec-dev`): every object gets a SAM2 mask,
   error 0.1 to 0.6 cm, about 0.37 s per call (0.03 s per mask). Still open: the time on the Jetson CPU. At
   about 4 s per mask, a table with 4 objects takes about 16 s. Known limits: objects closer than about 1.5 cm
   become one object, and objects under 2.5 cm (a flat sock, the plate) are not found.
3. Each session writes `TASK.md`, `memory/`, `skills/` and `code/<task>/controller.py`. The agent explores the
   task step by step and writes down what worked and what failed. Then it compiles the working steps into
   `controller.py:main(ctx)`, which runs without the agent and calls only service tools.
4. A skill is verified after 2 successful unattended runs. Verified skills go to a library that persists
   between sessions.
5. Practice runs in sim with the `selftest_errors.py` errors turned on, never in a noise-free sim. On the real
   robot, the budget is at most 4 episodes per task, because each episode needs the operator to reset the table.

Done when: a compiled `controller.py` repeats the can pick in sim without the agent, also with 8 px of depth
error, and finds the can with `find_objects` (no fixed pixels in the code).

Status of steps 3 to 5: built. The agent follows `docs/agents/compile-skill.md` and writes `code/<task>/TASK.md`,
`code/<task>/controller.py` and `memory/<task>.md`. `run_skill.py` runs a controller, appends each run to
`code/<task>/runs.jsonl`, and calls a skill verified after 2 successful unattended runs of the same
`controller.py`. `--verify` starts a sim service per scene and seed, with 8 px of depth error by default
(`robot_service.py --depth-shift`). The library is `code/`, kept in git. Claude Code (Sonnet, 12 turns, $0.30)
compiled `code/pick_can` through MCP, and it passed 4 of 4 runs in `lata_vaso` and `lata_caja`. The service tool
`run_skill` runs any verified skill for an agent, in-process, with the same checks, stop and audit per inner
call (`selftest_service.py`: 5 checks). Claude Code put the can in the tray with `run_skill pick_can` + `place`
($0.12). Asked without naming the skill, it used `pick` directly, because `pick_can` is one `pick`: skills pay off
when they hold several calls. Still open: a skill of more than one step, and a new skill appears only after a
service restart.

### Drawer test: first multi-step skill task (about 2 days)

The owner's first test of the skills idea. The flow: `run_skill open_drawer` (no AI), then the agent picks
each cup and puts it in the drawer (`find_objects`, `pick`, `place_at`; the cups move between runs), then
`run_skill close_drawer` (no AI). A drawer on a rail comes first, because a failure then points at the robot
service, not at the agent. A door on a hinge comes second: there Claude Code must find the arc itself, with
straight `move_tcp` steps.

Built so far, all in sim:

- Scenes `cajon` (a 28 cm wide unit on the table, its drawer slides 20 cm toward the robot, two 7 cm cups)
  and `puerta` (a cabinet whose door swings open on its left hinge). The part follows a hand that holds its
  handle; cups in the drawer move with it.
- `find_objects` reports a furniture handle: points 1.2 to 5 cm in front of the frontmost vertical face, at
  most 15 cm long. Error 0.7 to 1.4 cm, also with 8 px of depth error; no false handles in the other scenes.
- `set_hand` with `hook` and `fixed`, and `move_tcp` that pulls a held handle in straight lines.
- `move_tcp` checks clearance with the fingers as they are, `pick` approaches small objects with the fingers
  half open, and `place` lets go half open (`motion.HAND_RELEASE`): the open Revo2 is ~16 cm long, which does
  not fit in an open drawer. CALIBRATE both shapes on the real hand.
- `place_at`: place with the destination in meters, for a spot that the camera cannot point at well.
- `selftest_drawer.py`: the whole task with fixed logic, 3 seeds, 8 px of depth error.

The working parameters (approach, wrist angle, pull length, cup spots) live only in `selftest_drawer.py`. Keep
them out of every document an agent reads: finding them is the agent's task in the benchmark (`docs/BENCHMARK.md`).

Next: Claude Code compiles `open_drawer` and `close_drawer`, then runs the whole task through `run_skill`.
Then the door.

### Skill trust and real-robot exploration (about 2 days)

Comes before more benchmarks between models. The design is in `docs/adr/0005` to `0008`: the robot works with
nobody watching, a skill is a cache trusted by its run history, nothing resets the scene, and agents can
explore on the real G1 with an operator present.

Build: a run log and trust state per skill (`new`, `trusted`, `broken`), step-by-step watching for `new`
skills, the agent's final check of the task in fresh images, a start check in each skill step, and the
`ask_operator` tool. Then rewrite `sandbox/AGENTS.md` and `docs/agents/compile-skill.md` to match.

Built so far: all of the above, tested by `selftest_trust.py` with a scripted agent (10/10, no API). Not run yet
with a model agent, and not on the real G1.

Done when: in sim, a skill goes from `new` to `trusted` after 2 unassisted successes, goes to `broken` when its
own result disagrees with the final check, and is repaired by the agent. All of it with no access to the
simulation's true state.

### Furniture tools and the work pose (about 4 days)

The design is in `docs/adr/0009`: the service plans contact with furniture, a skill chooses the contact that
tolerates the most error, and a skill starts from a work pose.

1. `grasp_handle`, `pull_until` and `push_until` in the service, tested by `selftest_drawer.py --tools`. Then
   the guide tells agents to use them, and the `close_drawer` prompt states only the end condition.
2. One benchmark run to check that an agent compiles drawer skills with these tools, and that the skills pass
   the hidden seeds.
3. `mover_base` in sim, and a work-pose step at the start of the drawer skills.
4. Evaluate the waist on the crane as a way to reach the work pose without walking.

Done when: drawer skills compiled by an agent pass the hidden seeds (unit moved up to 3 cm, 8 px depth error).

Built so far (2026-12-10): steps 1 and 2. `selftest_drawer.py --tools` passes 12/12 on seeds 0 to 2 and on the
hidden seeds 100 to 102. Claude Code with Opus compiled `close_drawer` with the new tools in 160 s and 25 turns
($0.54 estimated, subscription), and the skill passed 3 of 3 hidden seeds. The run before the tools compiled
nothing in 452 s ($1.92). The palm push of decision 2 is not built: the hooked grasp with `push_until` passed
every seed.

### 3.4 FreeHand in a container (about half a day)

Issue #3.

Run microsoft/FreeHand in a container whose only MCP server is `robot_mcp.py`. It has no DDS access and no path
to the operator folder.

Done when: FreeHand does the can pick in sim through the service.

Built so far: the FreeHand 0.1.5 sandbox image and its runner in `bench.py`. FreeHand reaches the robot tools
through `freehand mcp call`, tested without a model call. Not run with a model yet.

### 3.5 Comparison in sim (about 1 day)

Issue #4, blocked by #2 and #3.

Compare `agent.py` with Fable, Claude Code through MCP, FreeHand, and compiled controllers. Same scenes, same
model where possible, several runs each. Measure success rate, cost per task, time per task and how often the
operator must step in. Nobody has reproduced the published RAX or FreeHand numbers, so this comparison is the
only evidence for this robot.

Built so far: the skill sandbox and `bench.py` (`docs/BENCHMARK.md`). Each trial runs one agent in its own
container, with only the robot tools and its workspace, and tests its skill on hidden seeds. Tasks:
`open_drawer` (scene `cajon`) and `close_drawer` (scene `cajon_abierto`). Matrix: Claude Code with Opus
and Fable; FreeHand with Opus, Fable, GPT-6.2 Astra and GPT-6.2 Sol.

Done when: a results table with at least 8 runs per system and scene, written into this file.

### 3.6 New architecture on the real robot

Issue #5, blocked by #1.

Starts only after the first real pick works with `agent.py`, because that pick proves the robot layer that
the new architecture depends on.

### Laundry stage 1

Issue #6, blocked by #2.

New scene in `robot_sim.py` (hinge, button, basket), a pinch grasp tool for soft objects (thumb and index on a
cloth corner; today's `pick` assumes a rigid upright object), and the open, close and press skills made with
the 3.3 flow. Done when: as in Stages above.

## Open items outside the main line

- Rehearsal exception for new skills (ADR-0006): the agent rehearses a new skill only when a failure would
  break or spill something, and the skill can undo itself, such as open and close. Today a new skill earns
  trust only from real task runs.

- Task 4, physical grasp in sim (branch `sim-physics-grasp`, commit `ead95e1`, paused): `SimRobot(physics=True)`
  works, but the simulated Revo2 does not hold a 6.6 cm can. The real-hand test before the first real pick
  decides the fix: capsule collision shapes for the fingers if the real hand holds the can, or a new closing
  sequence or tool point if it does not.
- A script that turns the ruler measurement from `check_real.py arm --aruco` into new `MOUNT_X`, `TCP_ALONG`
  and `OBJECT_RADIUS` values in `hand_model.py`, with a test for a known case.
- `push_until` on the real robot needs a stop on resistance, for example from the joint tracking error. In sim
  it stops when the hand slips off a drawer that reached its closed stop. On the real G1 the arm would push
  the furniture instead.
- `--record` fails in the container: the venv has no PIL (`ModuleNotFoundError: No module named 'PIL'`).
- README "Pendientes": waist pitch, pinch grasp for flat objects, learned stereo depth, chess.
