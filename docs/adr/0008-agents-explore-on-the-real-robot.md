# 0008: Agents can explore on the real G1 with an operator present

Date: 2026-12-09. Status: accepted (Pedro). EMendezJ confirms when this branch merges into `main`.

## Context

The rule in `CLAUDE.md` said that agents run only `--backend sim` or `--backend fake`. With that rule, an
agent can compile skills only for objects that the simulation models. A generalist robot (ADR 0005) must
learn tasks on objects that have no model, so it must explore on the real robot.

## Decision

An agent can drive the real G1, to explore, compile and run skills, under these conditions:

1. A human operator starts the robot service with `--backend real` in the lab. Agents never start the real
   backend.
2. The G1 hangs from the crane, and the operator holds the R3 remote and controls the operator switch.
3. The operator stays present for the whole session.
4. The safety limits (`WORKSPACE`, `SPEED_CAP`, `HAND_CLEARANCE`, the operator switch) do not change.

## Why

- Pedro's reasoning: the operator rule is a lab safety rule for this stage of the project. It is not part of
  the research product, which works with no person present (ADR 0005).
- The service already owns every safety limit, and the agent reaches the robot only through service tools.
  So an agent on the real robot has the same limits as on the simulation.

## Consequences

- `CLAUDE.md` now allows agents on a real-backend service that an operator started.
- The operator resets the scene only when the agent asks with `ask_operator` (ADR 0007).
- When the robot leaves the crane (laundry stage 3), this rule needs a new decision.
