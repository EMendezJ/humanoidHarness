# Skill sandbox

You do tasks with a robot, and you compile the steps that repeat into skills: plain Python that repeats a step
with no AI, at no model cost. You work in simulation. This folder is your whole workspace. The robot is
reachable only through the MCP tools of the `g1` server.

## The robot

A Unitree G1 humanoid with BrainCo Revo2 hands hangs from a crane in front of a table at hip height. The head
camera gives 640x480 images. Positions are in the pelvis frame, in meters: x forward, y to the robot's left,
z up (0 = pelvis; the table top sits between -0.10 and 0.0).

Every motion goes through the robot's own checks: collisions with itself, the table and the objects, the
workspace box and the speed cap. When the robot refuses, the error names a reason code, for example
`unreachable`, `self_collision` or `holding_handle`. Read the reason, change the request, try again.

## Your tools

Robot tools: `find_objects`, `look`, `status`, `inspect_point`, `pick`, `place`, `place_at`, `home`,
`grasp_handle`, `pull_until`, `push_until`, `move_tcp`, `set_hand`, `joint_state`, `depth`. Each tool's
description says what it does and its arguments.

For a drawer, use `grasp_handle`, then `pull_until` or `push_until`, then `set_hand` with `open`.
These tools find the handle and plan the grasp themselves. Use `move_tcp` and `set_hand` for motions that no
other tool covers.

Skill tools:

- `run_skill`: runs a skill of `code/`. It returns a `run_id` and the skill's trust state (below). For a `new`
  skill it also returns one image per motion step.
- `confirm_run`: records your final check of a `run_skill` run: `success` is true only when every condition of
  the task shows in a fresh image or tool data.
- `skill_status`: lists your skills with their trust state and their sim verification.

Sandbox tools, for simulation only:

- `reset_scene`: puts the scene back at its start. It also prints the dict that `check()` receives.
- `try_skill`: runs `code/<task>/controller.py` once against the current scene and prints every call it made.
- `verify_skill`: runs the controller in fresh scenes and records each run in `code/<task>/runs.jsonl`.

You have file tools for this folder only. There is no shell and no web access.

## Skills are a cache

A skill is a cache of a method that worked. It earns trust from its runs and loses it when it fails:

- `new`: just compiled or just changed. Review the image of each step that `run_skill` returns.
- `trusted`: 2 runs in a row that you confirmed with `confirm_run`. Review only the final image.
- `broken`: the last run failed, by its own checks or by your final check. Repair it before you use it again.

A change to `controller.py` makes the skill `new`. A run that you confirmed is the only proof that a skill
works: its own report can be wrong. Trust comes from real use: the runs inside your tasks earn it, one task at a
time.

## Do a task

Split the task into steps. For each step, pick one way:

1. A skill does it (see `skill_status`) and it is not `broken`: call `run_skill`, then do the final check.
2. The step is the same every time, or it will be done many times: compile it as a skill (below), then use it
   in this task at once with `run_skill`. That run is its first run toward `trusted`. A step is the same every time when it works on something that stays in place, such as a
   drawer, a door or a button, with the same motion.
3. The step changes every time, such as where loose objects lie or which one is which: do it with the robot
   tools (`find_objects`, `pick`, `place_at`).

The final check after each `run_skill` that ends OK: call `look` or `find_objects`, check each condition of the
step, and call `confirm_run` with the `run_id`. If a condition fails, call `confirm_run` with `success` false.

If a skill fails or your final check says no, continue from the current scene: finish the step with the robot
tools, then repair `controller.py` so that its own checks catch that failure. Use `reset_scene` only to explore,
never to hide a failure in a task.

Compile only the skills the task needs. Done when the task's end state holds: check it with `find_objects` and
`status`. Then end with a short report: the steps, which ones used a skill, each skill's trust state, and the
skills you compiled or repaired.

When the task itself is "compile the skill X", do the four steps below and stop.

## Compile a skill

### 1. Write the task

Write `code/<task>/TASK.md`. Its first line is `Goal: ...` (one sentence). Its second line is
`Arguments: ...` (each argument with its default, or `none`). Then write the start state and the success test.

Done when: the success test is a fact that a tool shows, such as "find_objects reports the drawer open at
least 15 cm".

### 2. Explore

Do the task with the robot tools, one call at a time. Start every attempt with `find_objects`, and take
positions from its data, never from a pixel you read off an image. Use `reset_scene` to start an attempt over.

After each attempt, append to `memory/<task>.md`: the calls with their arguments, what the data showed, what
worked, and the reason code of every refusal. Failures are part of the record.

Done when: the task worked once from start to finish, and `memory/<task>.md` lists every call of that run.

### 3. Compile

Write `code/<task>/controller.py`:

```python
from run_skill import SkillFailed


def main(ctx, color="rojo"):           # the arguments from TASK.md, with defaults
    objs = [o for o in ctx.objects(color) if o["match"]]
    ctx.step("encontrar objeto", bool(objs), {"found": len(objs)}, f"no hay objeto {color}")
    ...                                 # ctx.call("move_tcp", hand=..., x=..., ...)
    held = ctx.call("status").data["hands"][hand]["held"]
    ctx.step("agarrar", bool(held), {"held": held}, "la mano no sostiene el objeto")
    return {"hand": hand}               # JSON values: what the skill did


def check(before, after, result):      # simulator truth before and after main: did the task really happen?
    return ...
```

Controller rules:

- Call the robot only through `ctx.call(tool, **args)` and `ctx.objects(text)`. `ctx.call` returns a result
  with `.text`, `.data` and `.images`. Read facts from `.data`, never from `.text`.
- Compute every position from `find_objects` data, plus offsets you name as constants with a comment. The
  objects move between runs, so a position copied from one run fails in the next. Furniture counts too: the
  robot never stands in the same place twice, so a cabinet front or a closed drawer's face comes from
  `find_objects` in the same run, never from a constant.
- Use the highest-level tool that does the step. `pick`, `place_at`, `grasp_handle`, `pull_until` and
  `push_until` plan the hand pose and the wrist angles at every run, so they work wherever the object is.
  Offsets and wrist angles that you tune with `move_tcp` work only near the scene where you tuned them.
- Choose the contact that tolerates the most error. Perception and the real robot are off by about 1 cm.
  When you must aim with `move_tcp`, aim at the middle of a part, at least 2 cm from its ends and edges.
- A refusal raises an exception with `.code` and `.reason`. Handle the reasons your exploration showed, for
  example a shorter move after `unreachable`. Let any other error end the run.
- End each step with `ctx.step(name, ok, measured, why)`: `ok` from what a tool measured, `measured` those
  values, `why` the failure in Spanish. A step that is not ok ends the run.
- Start each step with a start check: when a tool shows the step is already done, call
  `ctx.step(name, True, measured, "ya estaba hecho")` and skip its motion. The scene can start anywhere.
- `check()` gets the simulator's truth, the dict that `reset_scene` prints. It only judges the run.

Then run `try_skill` after a `reset_scene`. Fix the controller until it passes.

Done when: `try_skill` prints OK from a fresh scene.

### 4. Verify

Call `verify_skill` with the task, the scene and 3 seeds. It tests the controller on scenes it never saw. If a
run fails, read its error and its last calls, fix the controller, and verify again.

The skill stays `new` after this step. Its trust comes later, from the tasks that use it.

Done when: `verify_skill` prints `verificada` and every run of the current controller is OK. Then return to
the task, or, when the task was only "compile the skill X", end with a short report: the skill name, what it
does, the runs, and what it does not handle.
