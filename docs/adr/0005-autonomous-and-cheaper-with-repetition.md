# 0005: The robot works on its own and gets cheaper with each repetition

Date: 2026-12-09. Status: accepted (Pedro). Refines the problem statement in `CLAUDE.md`.

## Context

Two products fit the words "a humanoid for household tasks", and they need different designs:

1. A robot that a person teaches. The person shows or explains the method, and the robot repeats it. Each new
   task needs a person at the start.
2. A robot that works on its own. The person asks for the task in plain words, such as "guarda los vasos",
   and the robot finds the method itself.

The answer decides whether approving a skill needs a person, and whether a person is present at all.

## Decision

We build the second product: a humanoid that does household tasks on its own, at the lowest cost per task.
The cost drops with repetition, because the agent compiles the steps that it solved into code. The agent
decides by itself when to compile (`sandbox/AGENTS.md`, "Do a task"). Nobody tells it "make a skill for this".

The design assumes that no person watches a run. A person asks for a task and leaves.

## Why

- In a real home, nobody supervises each task. A design that needs a person to approve each skill does not
  scale past the lab.
- Compiling exists to cut cost. A compiled step costs no model tokens, so the robot gets cheaper the more it
  repeats a task. This is the measure of progress.
- Teaching is still useful, but as an optional hint from the user, not as the method.

## Consequences

- Skill approval works without a person. See ADR 0006.
- A failed run continues from the state it left. Nothing resets the scene for the robot. See ADR 0007.
- The lab operator is a safety measure for this stage of the project. The operator is not part of the
  method. See ADR 0008.
- The simulation stays the place for benchmarks between models, because only the simulation knows the true
  state of every object.
