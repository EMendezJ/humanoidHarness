# 0002: Keep the robot layer, replace only the agent layer

Date: 2026-12-09. Status: accepted.

## Context

The owner considered merging two outside projects, RAX (robot-agent-exploration/rax: an agent explores a task
and compiles it into a program) and FreeHand (microsoft/FreeHand: one shell, the model decides), or starting
over. About 3,100 of the 3,500 lines are the robot layer: IK, collision checks, perception, the Revo2 model, the
DDS driver and the fake G1. Any new design needs that layer.

A review on 2026-12-09, treating every claim as unverified until checked:

- RAX is a CoRL 2026 late-breaking result with no independent reproduction, 2 contributors, and a G1 that runs
  only in simulation. Its own issues confirm assisted grasping in BEHAVIOR-1K, no sensor noise in sim, and 8 to
  128 practice episodes per task.
- Two later studies (Apple's AMP1, arXiv 2611.09892, and a 470k-rollout study, arXiv 2611.34778) support the
  idea of an agent in the loop with deterministic tools for precise motion.
- HomeBody (Stanford-TML/homebody) runs on a real G1 with MuJoCo, SAM2 and Claude Code or Codex. It is the
  closest reference.

## Decision

Keep the robot layer. Replace only the agent layer. Take ideas from RAX and HomeBody (compiled skills,
memory), but use the code of neither. Run FreeHand as one more agent behind the robot service (task 3.4).

## Consequences

- No rewrite; the sim tests keep passing through each change.
- A robot-layer piece is replaced only when a test shows that the current one fails, and the replacement goes
  behind the service interface. Candidates: mink or cuRobo for IK and planning, GraspGen for grasps,
  FoundationStereo for depth.
- The comparison in task 3.5 is the only evidence for this robot, because nobody has reproduced the published
  numbers.
