# 0007: No scene reset, skills start from any state, and ask_operator in the lab

Date: 2026-12-09. Status: accepted (Pedro). Built: `ctx.step()` for step checks, the `ask_operator` tool and
`operator_console.py`.

## Context

In the simulation, `reset_scene` puts every object back in a known place, so each try starts clean. On the
real robot nothing resets by itself. In a home, nobody resets the scene after a failure.

## Decision

- A failed run continues from the state it left. The agent finishes the task with tools and repairs the
  skill (ADR 0006).
- Each skill checks the scene when it starts and skips the steps that are already done. For example, if the
  drawer is already open, `open_drawer` reports success and does not pull.
- In the lab, the agent has the tool `ask_operator(message)`. The message appears in the operator's terminal
  (`python operator_console.py --dir <operator-dir>`), for example "Se cayó un vaso, ponlo en la mesa". The
  tool waits until the operator presses Enter, which answers `listo`. The agent uses it only when it cannot
  continue with its own tools. In the skill sandbox nobody answers, so the tool refuses with `no_operator`.
- Every `ask_operator` call goes into the run log. A run with a call is an assisted run.

## Why

- A robot that works alone (ADR 0005) must recover from its own failures. A skill that needs a clean start
  fails in every real home.
- Starting from any state makes skills stronger, and it makes most resets unnecessary.
- The operator still helps when the robot is stuck. Logging each call keeps assisted runs out of the trust
  count, so a skill cannot become `trusted` with hidden help.

## Consequences

- Skills need a start check for each step, not only an end check.
- The run log shows how often each skill needed help. That number is a measure of autonomy.
- In the product, `ask_operator` becomes a message to the user, such as "no pude terminar, revisa el
  cajón". That design is out of scope for now.
