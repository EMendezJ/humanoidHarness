# humanoidHarness

An LLM agent drives a Unitree G1 humanoid with BrainCo Revo2 hands for table-top manipulation. The robot hangs
from a crane in debug mode and works on a table at hip height. Everything runs in MuJoCo simulation today. The
real G1 deploy is in progress. Two people work on this repo: EMendezJ (owner) and Pedro.

## The problem

A robot that a person can give a new household task to in plain words, without reprogramming. Two needs pull in
opposite directions:

- Steps that change every time (where the clothes landed, which object is which) need an agent that looks at
  the camera and reasons.
- Steps that are the same every time (open a door, press a button) need a deterministic program: same result
  every run, no AI cost per run.

The project answer: the agent explores a new task once, then compiles the steps that worked into a skill (a
plain Python controller). Later runs call the skill and use the agent only for the changing steps. The agent
decides by itself when to compile, and the robot gets cheaper with each repetition. The design assumes that
nobody watches a run (`docs/adr/0005`). A skill is a cache: it earns trust from its run history and loses it
when it fails (`docs/adr/0006`). The final proof is a table-top laundry task. See `docs/ROADMAP.md`.

## Architecture: three layers

1. Robot service (`robot_service.py`): the only process that commands the robot. It owns every safety
   limit: workspace box, joint speed cap, collision checks, the operator's arm switch, stop and audit log.
2. Workspace: exploration notes in `memory/`, compiled skills in `code/<task>/controller.py`, run and
   verified by `run_skill.py`.
3. Agent: `agent.py` (Fable 5.2, fixed tools, no file access) or any MCP agent through `robot_mcp.py`
   (Claude Code today, FreeHand later).

Agents reach the robot only through tools (ZMQ via `service_client.py`, or MCP via `robot_mcp.py`). The why is
in `docs/adr/`.

## Rules

- A new robot ability is a new service tool: declare it once in `tool_catalog()` in `robot_service.py`, with its
  description, argument schema and handler, built on `Motion` in `motion.py`. It then gets the same argument
  checks, collision checks, operator switch, stop and audit as `pick`, and `robot_mcp.py` and `agent.py` list it
  from the catalog.
- A tool returns text, data and images. Put every fact that a controller needs in data. When a tool refuses,
  raise `MotionError` with a reason code from `motion.REASONS`. The service returns it as error code `refused`
  with that `reason`. Code reads the reason, never the Spanish text.
- Safety limits (`WORKSPACE`, `SPEED_CAP`, `HAND_CLEARANCE`, the operator switch) change only with a human's
  explicit decision. Propose the change and wait.
- Agents run `--backend sim` or `--backend fake`, or use a `--backend real` service that a human operator
  started in the lab, with the G1 on the crane, the R3 remote in hand and the operator present. Agents never
  start `--backend real` themselves (`docs/adr/0008`).
- Messages that the robot returns to an agent are in Spanish. Code comments, commit messages and these docs
  are in English. The README is in Spanish.
- `main` is the stable branch. Work happens on a branch and is merged after both people agree.

## Run and test

In this lab's dev container (`vanttec-dev`), load the environment first. Other setups: README, "Instalación".

```bash
docker exec -it vanttec-dev bash
source /opt/ros/humble/setup.bash; source /opt/humanoid/venv/bin/activate
cd /vanttec/humanoide/humanoidHarness; export MUJOCO_GL=egl
```

A change to `motion.py`, `robot_service.py` or `robot_sim.py` is done when these pass:

```bash
python selftest_sim.py --seeds 1         # oracle pick and place, no API: 12/12
python selftest_service.py --seeds 1     # same through the service, plus stop, switch, low-level tools, service crash and run_skill: 25/25
```

A change to `skill_library.py` or to the `run_skill`, `confirm_run` or `ask_operator` tools is done when
`python selftest_trust.py` passes (10/10): trust states from confirmed runs, with no simulator truth.

A change to drawer handling (handles, `fixed` holds, `grasp_handle`, `pull_until`, `push_until`, `place_at`,
the `cajon` scene) is done when `python selftest_drawer.py` and
`python selftest_drawer.py --tools --seed-start 100` pass. A change to `find_objects` is done when `python selftest_find.py` passes (all OK, error under 2 cm; add `--seg-host 127.0.0.1` when `segment.py serve` runs).

Other tests: `selftest_errors.py` (calibration error tolerance), `selftest_dds.py` and
`selftest_service.py --backend fake` (real-robot code against `fake_g1.py` over DDS).

## Measurements

After a run that measures cost, time or success rate (an agent run, a skill verification, a perception
benchmark), add a row to `docs/measurements.csv` with `measurements.py`. See `docs/MEASUREMENTS.md`.

## Compiling skills

When a person asks you to teach the robot a task or make it a skill, follow `docs/agents/compile-skill.md`.
Skills live in `code/<task>/`, exploration notes in `memory/<task>.md`, and `python run_skill.py --status`
lists them.

To measure how well an agent compiles skills, run `bench.py` (`docs/BENCHMARK.md`). Keep the working drawer
parameters out of every file under `sandbox/` and in the task prompts: the agents must find them.

## Agent skills

### Issue tracker

Work items are GitHub issues in EMendezJ/humanoidHarness; `docs/ROADMAP.md` sets their order. See `docs/agents/issue-tracker.md`.

### Domain docs

Single-context: `GLOSSARY.md` and `docs/adr/` at the repo root. See `docs/agents/domain.md`.
