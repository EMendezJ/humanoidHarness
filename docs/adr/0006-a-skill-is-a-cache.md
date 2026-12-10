# 0006: A skill is a cache of a solved method, trusted by its run history

Date: 2026-12-09. Status: accepted (Pedro). Replaces the rule in ADR 0003 that a skill is verified after 2
unattended runs before use. Built: `skill_library.trust()`, the `run_skill` and `confirm_run` tools, and
`selftest_trust.py`.

## Context

ADR 0003 verified a skill once, in a separate step, before agents use it. On a real robot this gate has
three problems:

- Without the simulation, nothing knows the true state of an object. A generalist agent meets objects that
  have no model in the simulation, so the gate cannot run there.
- A gate that needs a person to judge success does not fit a robot that works alone (ADR 0005).
- A skill that passed the gate once can still fail on the next scene. The gate says nothing about that run.

A skill runs again every time the task repeats, and each run can check its own result. So each run is
already a test.

## Decision

A skill is a cache: a saved solution, used so the agent does not solve the same step again. Like any cache,
it needs no entry exam. It loses trust when it fails, and the agent repairs it.

Each skill has one of three trust states, kept from its run log:

1. `new`: just compiled or just repaired. When the agent runs it, the agent looks at camera images after
   each step. This costs tokens, but it catches errors early.
2. `trusted`: after 2 successful runs in a row with no operator help. The skill runs alone. The agent looks
   once at the end to check the task.
3. `broken`: the last run failed. The agent takes control with tools from the current state, finishes the
   task, and repairs the skill. The repaired skill is `new` again.

A run succeeds when two checks agree:

- The skill's own result. Each step returns `{ok, measured, why}` from what it measured with tools.
- The agent's final check. The agent checks each condition of the task in fresh camera images.

If the skill reports success and the images show failure, the skill is wrong and becomes `broken`. This is
how the system finds the difference between what the skill says and what is true, with no simulation.

## Why

- Pedro's reasoning: approving a skill makes little sense if the skill runs again anyway. Each run either
  confirms the skill or shows that it needs a fix.
- The trust states set how much the agent watches. Watching costs tokens. A `trusted` skill costs one look
  per task, so the cost falls as trust grows (ADR 0005).
- The final check is one model call per task. Doing the task with tools costs many calls.
- The same rule works in the simulation and on the real robot, for any object.

## Consequences

- A controller that runs with no agent at all (`python run_skill.py`) has only its own checks. Its result
  counts in the run log, but a mismatch with the truth stays hidden until an agent looks.
- Trust comes from real use. The agent runs a new skill inside the task that needed it, with no rehearsal
  runs first. In the first store_cups run with this flow (FreeHand Sol, 2026-12-09), a rehearsal cycle was
  part of the extra $0.29 and 3.6 min, not measured apart. Many tasks cannot be rehearsed, such as pouring
  water. A rehearsal exception is future work (`docs/ROADMAP.md`).
- The first runs of a `new` skill can knock over or drop objects. The service safety limits (`WORKSPACE`,
  `SPEED_CAP`, `HAND_CLEARANCE`, the operator switch) stay active on every run. Step-by-step watching in
  `new` covers the rest.
- A run that needed `ask_operator` (ADR 0007) does not count as a success for trust.
- The benchmark in the simulation (`bench.py`) still tests skills on hidden seeds against the true state,
  because it compares models, not skills in use.
- The step-by-step watching does not pause the robot. `run_skill` keeps one image after each motion of a `new`
  skill (at most 8), and the agent reviews them when the run ends. A pause after each step is future work.
- The sim verification (`verify_skill`, `run_skill.py --verify`) stays for the benchmark. It does not change
  the trust state.
