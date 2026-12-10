# Skill sandbox for FreeHand (docs/BENCHMARK.md). Same contract as the Claude Code sandbox: only the agent and its
# workspace (/work, a bind mount); the robot is one MCP URL. FreeHand's only tool is bash, so the container also has
# python3, to let the agent check its controller's syntax.
FROM python:3.12-slim
ARG FREEHAND_VERSION=0.1.5
RUN pip install --no-cache-dir freehand-ai==${FREEHAND_VERSION}
ENV FREEHAND_HOME=/freehand-home
WORKDIR /work
ENTRYPOINT ["freehand"]
