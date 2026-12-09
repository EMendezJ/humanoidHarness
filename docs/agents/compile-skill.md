# Compile a skill

Use this when a person asks you to teach the robot a task, or to turn a task into a skill. You explore the task
in sim through the robot tools, then you write a controller: plain Python that repeats the task with no AI. The
result is a verified skill in `code/<task>/`. See ADR-0003 for why.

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

Done when: the success test is a fact a tool or the simulator can show, such as "the right hand holds the can
and the can is 5 cm higher than at the start".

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
    if not objs:
        raise SkillFailed(f"no hay objeto {color}")
    ...                                 # ctx.call("pick", x=..., y=..., hand=..., object=...)
    return {"hand": hand}               # JSON values: what the skill did


def check(before, after, result):      # sim ground truth (name -> [x, y, z]): did the task really happen?
    return after["lata_verde"][2] > before["lata_verde"][2] + 0.05
```

Rules for a controller:

- Call the robot only through `ctx.call(tool, **args)` and `ctx.objects(text)`. Read facts from `.data`, never
  from `.text`.
- Choose objects from `find_objects` data. Fixed pixels and fixed coordinates break when an object moves.
- After the last motion, test the success condition with a tool (for example `status`) and raise
  `SkillFailed` when it is false.
- A refusal raises `ToolError` with `.reason` (`motion.REASONS`). Handle the reasons that exploring showed,
  for example try the other grasp after `hand_clearance`. Let any other error end the run.
- `check()` runs only in sim, as an independent test of success. It never changes what `main` does.

Done when: `controller.py` has `main` and `check`, and it holds no pixel or coordinate number.

## 4. Verify

Run, in the dev container:

```bash
python run_skill.py code/<task> --verify --scenes lata_vaso,lata_caja --seeds 2
```

It starts its own sim service for each scene and seed, with 8 px of depth error. Each run goes to
`code/<task>/runs.jsonl`. If a run fails, read its error, fix `controller.py` and run the command again. A
change to `controller.py` starts the count from zero.

Add `--record` to the last run of that command, so the result goes to `docs/measurements.csv`.

Done when: the command prints "verificada" and every run is OK. Then tell the person the skill name, the runs,
and what the controller does not handle. Agents can call the skill with the `run_skill` tool after the robot
service restarts, because the service reads the verified skills when it starts.
