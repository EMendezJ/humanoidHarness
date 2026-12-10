# 0003: Compiled skills for fixed steps, the agent for changing steps

Date: 2026-12-09. Status: accepted. Built in task 3.3. The verification rule is replaced by ADR 0006.

## Context

An agent run through Claude Code costs about $0.20 for one pick in sim, most of it Claude Code's own context
(about 40,000 tokens per turn). `agent.py` costs about $0.07 per pick with a short prompt and fixed tools, but
it cannot write files, so it learns nothing between sessions. Either way, an agent pays model cost on every run
and can choose differently each time.

## Decision

Three ways to use the robot, all through the robot service:

- `agent.py` for tasks that the built-in tools already cover, such as pick and place of rigid objects.
- An MCP agent with file access (Claude Code, later FreeHand) to make new skills: it explores a new task in
  sim, writes what it learned to `memory/`, and compiles the working steps into `code/<task>/controller.py`.
- The compiled controller to repeat a verified skill with no AI: zero model cost, same result every run.

A skill is verified after 2 successful unattended runs. A controller finds objects with the `find_objects`
service tool, never with fixed pixels, because it cannot look at the image the way an agent does.

## Consequences

- Making a skill costs agent runs once; repeating it is free. The saving pays back only for tasks that repeat.
- A controller can fail when the scene changes a lot. Then an agent steps in again or fixes the controller.
- Agents call verified skills as tools, mixed with their own steps (the laundry goal in `docs/ROADMAP.md`).
