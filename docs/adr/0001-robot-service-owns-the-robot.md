# 0001: One robot service owns the robot

Date: 2026-12-09. Status: accepted. Commit `13b68c3`.

## Context

The first version ran the agent loop, the skills and the robot driver in one process (`agent.py`). Any new
agent (Claude Code, FreeHand) would have needed its own copy of the safety checks, and a bug in an agent could
reach the motors directly.

## Decision

`robot_service.py` is the only process that commands the robot. Agents send tool calls over ZMQ
(`service_client.py`) or MCP (`robot_mcp.py`). The service owns every limit: argument checks, the workspace
box, the joint speed cap per backend, collision checks, the operator's arm switch (`<operator-dir>/armed`),
stop, and the audit log in `runs/<date>_service_<backend>/audit.jsonl`. Errors have one shape for every client:
`code` (`skill`, `rejected`, `stopped`, `disarmed`, `bad_request`, `internal`, `unavailable`), `message`, `retry`.

Amended 2026-12-09: the code `skill` is now `refused`, because in GLOSSARY.md a skill is a verified task step.
Errors also carry `reason` (a reason code from `motion.REASONS` when `code` is `refused`), and
every tool returns `text`, `data` and `images`, so compiled controllers read data, not Spanish text.

## Consequences

- An agent can be replaced without touching safety code, and the agent's sandbox has no path to the robot or
  to the operator folder.
- Every new robot ability is a service tool, so it gets the same checks for free.
- The control layer under the service can change later (crane to walking) without changing agents or skills.
