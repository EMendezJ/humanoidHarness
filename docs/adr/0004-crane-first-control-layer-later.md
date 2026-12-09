# 0004: Prove the logic on the crane first, change the control layer later

Date: 2026-12-09. Status: accepted.

## Context

The G1 works hanging from a crane in debug mode (`rt/lowcmd`): all 29 joints are commanded by this code, so the
robot cannot balance and does not walk. Its arms reach only a strip of the table at hip height. Teleoperation
can walk because it uses Unitree's own controller; `rt/arm_sdk` motion mode moves the arms while that controller
balances, but Unitree issue #146 reports balance problems with the 3-DOF waist. Real household tasks, such as
a washing machine, need walking and crouching.

## Decision

Build and prove the agent, the skills and the service with the robot on the crane: first in sim, then on the
real G1 (laundry stages 1 and 2 in `docs/ROADMAP.md`). Only after that, change the control layer under the
service (motion mode or a whole-body controller) as a separate project (stage 3).

## Consequences

- Failures in the logic stay cheap and safe while it is being built: the robot cannot fall.
- Stage 1 and 2 tasks must fit the crane reach: a table-top box with a hinged lid stands in for the machine.
- The service tools must not depend on how the robot balances, so that stage 3 changes only the code under them.
