# Compile a skill

Use this when a person asks you to teach the robot a task, or to turn a task into a skill. You explore the task
in sim through the robot tools, then you write a controller: plain Python that repeats the task with no AI. The
result is a skill in `code/<task>/`. A skill is a cache: it earns trust from runs that an agent confirmed, and it
loses trust when it fails. See ADR-0003 and ADR-0006 for why.

You need the MCP robot tools (`robot_mcp.py`) connected to a sim service, and a shell in the dev container
(`CLAUDE.md`, "Run and test"). If the service is not running, ask the person to start it:

```bash
python robot_service.py --backend sim --scene lata_vaso --seed 0 --depth-shift 8 --unattended \
    --operator-dir /tmp/hh_op && touch /tmp/hh_op/armed
```

`<task>` is a short snake_case name, such as `pick_can`.

## 1. Write the task

Write `code/<task>/TASK.md`. Start it with a line `Goal: ...` (one sentence) and a line `Arguments: ...` (for
example the object color and its default). Agents see these two lines in the `run_skill` tool. Then write what
must be true at the start, and the success test.

Done when: the success test is a fact a tool can show, such as "`status` reports that the right hand holds the
can".

## 2. Explore

Do the task with the robot tools, one call at a time. Start every task with `find_objects`, and choose the
object from its data (color, size, position, reachable), never from a pixel you read off the image. The
controller has no eyes: it can use only what a tool returns in data.

After each attempt, write in `memory/<task>.md`: the calls, what the data showed, what worked, and the reason
code of every refusal. Write failures too. They tell the controller which cases to check.

Done when: the task worked at least once from start to finish, and `memory/<task>.md` lists every call that the
working run used.

## 3. Compile

Write `code/<task>/controller.py`:

```python
from run_skill import SkillFailed


def main(ctx, color="verde"):          # arguments from TASK.md, with defaults
    objs = [o for o in ctx.objects(color) if o["match"]]
    ctx.step("encontrar lata", bool(objs), {"found": len(objs)}, f"no hay objeto {color}")
    ...                                 # ctx.call("pick", x=..., y=..., hand=..., object=...)
    held = ctx.call("status").data["hands"][hand]["held"]
    ctx.step("agarrar", bool(held), {"held": held}, "la mano no sostiene la lata")
    return {"hand": hand}               # JSON values: what the skill did


def check(before, after, result):      # sim ground truth (name -> [x, y, z]): did the task really happen?
    return after["lata_verde"][2] > before["lata_verde"][2] + 0.05
```

Rules for a controller:

- Call the robot only through `ctx.call(tool, **args)` and `ctx.objects(text)`. Read facts from `.data`, never
  from `.text`.
- Choose objects from `find_objects` data. Fixed pixels and fixed coordinates break when an object moves.
  Furniture counts too: the robot never stands in the same place twice, so a cabinet front or a closed
  drawer's face comes from `find_objects` in the same run, never from a constant.
- Grip with margin. Aim at the middle of the part you grip, at least 2 cm from its ends and edges. Perception
  and the real robot are off by about 1 cm, so a target near an end misses.
- Measure again with the hand close. After the approach waypoint and before the hand closes, call
  `find_objects` again and compute the grip target from the new data.
- Tune each grip offset for one set of wrist angles, and use those angles for the last approach. When a move
  to a waypoint is refused, try the other angles of a list you name as a constant.
- End each step with `ctx.step(name, ok, measured, why)`: `ok` from what a tool measured, `measured` those
  values, `why` the failure in Spanish. A step that is not ok ends the run. These are the skill's own checks.
- Start each step with a start check: when a tool shows that the step is already done, call
  `ctx.step(name, True, measured, "ya estaba hecho")` and skip its motion. Nothing resets a real scene, so a
  skill can start anywhere (ADR-0007).
- A refusal raises `ToolError` with `.reason` (`motion.REASONS`). Handle the reasons that exploring showed,
  for example try the other grasp after `hand_clearance`. Let any other error end the run.
- `check()` runs only in sim, as an independent test of success for `run_skill.py --verify` and the
  benchmark. It never changes what `main` does, and it never changes the trust state.

Done when: `controller.py` has `main` and `check`, and it holds no pixel or coordinate number.

## 4. Test in sim

Run, in the dev container:

```bash
python run_skill.py code/<task> --verify --scenes lata_vaso,lata_caja --seeds 2
```

It starts its own sim service for each scene and seed, with 8 px of depth error. Each run goes to
`code/<task>/runs.jsonl`. If a run fails, read its error, fix `controller.py` and run the command again. A
change to `controller.py` starts the count from zero.

Add `--record` to the last run of that command, so the result goes to `docs/measurements.csv`.

Done when: the command prints "verificada" and every run is OK.

## 5. Hand it over

Ask the person to restart the robot service, because it reads the skill list when it starts. The skill starts
`new`. It earns trust from real use: each time an agent runs it in a task with the `run_skill` tool, reviews the
image of each step and records its final check with `confirm_run`. Two confirmed runs in a row make it
`trusted`. No rehearsal runs are needed (ADR-0006).

Done when: `python run_skill.py --status` lists the skill as `new`. Then tell the person the skill name, the
runs, and what the controller does not handle.

On the real robot the same loop holds with no simulator: a `trusted` skill becomes `broken` when a run fails,
and the agent repairs it (ADR-0006).
