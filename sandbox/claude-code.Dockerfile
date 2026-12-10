# Skill sandbox for Claude Code (docs/BENCHMARK.md). The container holds only the agent and its workspace
# (/work, a bind mount). It reaches the robot through one MCP URL and holds no file of this repo.
FROM node:22-slim
ARG CLAUDE_CODE_VERSION=2.1.337
RUN npm install -g @anthropic-ai/claude-code@${CLAUDE_CODE_VERSION} && npm cache clean --force
ENV DISABLE_AUTOUPDATER=1 DISABLE_TELEMETRY=1 DISABLE_ERROR_REPORTING=1 MCP_TOOL_TIMEOUT=3600000 \
    BASH_DEFAULT_TIMEOUT_MS=600000
USER node
WORKDIR /work
ENTRYPOINT ["claude"]
