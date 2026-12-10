# Skill benchmark

The benchmark measures how well each agent compiles a skill, and at what cost. One trial gives one task to one
agent in a sandbox. The agent explores the task in simulation, writes `controller.py`, and verifies it. Then
`bench.py` tests the controller again with seeds that the agent never saw.

## Why

The project claims that an agent can explore a new task once and compile it into a verified skill. Two
questions decide which agent the robot uses:

1. Which model compiles skills best, at what price, and how fast?
2. Does a minimal harness (FreeHand) do as well as or better than a full one (Claude Code)?

Each answer needs the same task, the same tools, the same information and the same tests for every agent.
Each trial also needs a full record, so that a person can audit how the agent got its result.

## Rules for a fair comparison

- The agent sees only what a deployed robot gives it: the robot tools, the sandbox tools and its own
  workspace. It does not see this repo, the tests, the roadmap or another model's skills.
- To compare models, run them in the same harness. To compare harnesses, run the same model in each. A trial
  that changes both at once does not say which change caused the difference.
- A skill passes only when the agent verified it and the hidden seeds pass too.
- Each library holds the skills of one harness and one model. A model never reuses another model's skills.

## The matrix

| Harness | Models |
|---|---|
| Claude Code 2.1.337 | Opus 5.5, Fable 5.2 |
| FreeHand 0.1.5 | Opus 5.5, Fable 5.2, GPT-6.2 Astra, GPT-6.2 Sol |

FreeHand runs Anthropic models too (`--provider anthropic`). So Opus and Fable in both harnesses give the
harness comparison, and the four models in FreeHand give the model comparison. Astra and Sol in Claude Code
need a gateway that translates the Anthropic API to OpenAI's (for example LiteLLM). That gateway is not built.

The two harnesses differ in more than the prompt:

- Claude Code gets the robot tools as native tools, and sees the camera images.
- FreeHand has one `bash` tool. It reaches the robot with `freehand mcp call g1 <tool> '<json>'`. A tool's
  images are saved as files in the sandbox, and the model reads only the text and the data.
- Claude Code runs without a shell. FreeHand's shell is its only tool. Both reach the same robot and the same
  model APIs, and nothing else.

## How a trial runs

`bench.py run` does these steps on the host:

1. It copies the library `bench/<harness>/<model>/` to `runs/bench/<harness>/<model>/<task>/<time>/work`.
2. It starts the robot container: the `vanttec-dev` image with `robot_mcp.py --workspace work --http`.
   `robot_mcp.py` starts its own sim service and serves MCP on the private Docker network `hh-bench`.
3. It starts the agent container. It mounts only `work` at `/work` and reaches the robot through one URL.
4. When the agent stops, it copies `controller.py` and runs it on 3 hidden seeds (100, 101, 102).
5. It writes `result.json`, adds a row to `docs/measurements.csv`, and copies a passing skill into the
   library with a `PROVENANCE.json`.

The agent gets these sandbox tools besides the robot tools: `reset_scene`, `try_skill`, `verify_skill` and
`skill_status`. Its instructions are `sandbox/AGENTS.md`, copied into the workspace. The task prompts are in
`TASKS` in `bench.py`.

## Isolation

The trial runs on the Docker network `hh-bench`, which is internal: it has no route out. Three containers sit
on it:

1. The agent container holds the agent, its credential and `/work`.
2. The robot container runs `robot_mcp.py` and the agent's `controller.py`. It holds the repo read-only,
   without `docs/`, `code/`, `memory/`, `bench/`, `runs/`, `sandbox/`, `selftest_drawer.py` and the
   top-level docs. It holds no API key: `bench.py` copies only the variables listed in `ROBOT_ENV`. It writes
   only to the trial folder.
3. The egress proxy (`sandbox/egress_proxy.py`) is the only way out. It allows HTTPS to `api.anthropic.com`
   and `api.openai.com`, and logs every request to `egress.log`. The repo is public, so an agent with web
   access could read the answer on GitHub.

Claude Code also runs with file tools only: no shell, no web and no subagents.

The `vanttec-dev` container is not used for trials, because it holds an Anthropic key in its environment.

Known gaps:

- A controller can still read the robot source modules (`motion.py`, `robot_sim.py`). Those modules hold
  the scene geometry. The audit shows any such read, because the controller code is in the trial folder.
- The scene seeds move the cups by up to 8 mm and the furniture unit by up to 3 cm sideways and 0.5 cm in x
  (`FURN_JITTER` in `robot_sim.py`). A larger x shift puts the handle out of reach or, with the drawer open,
  out of the camera view. So a fixed handle position fails some seeds, but a small error in x can still pass.

## Set up

You run these once. Docker and the `vanttec-dev` image must exist.

```bash
docker build -t hh-sandbox-claude-code:2.1.337 -f sandbox/claude-code.Dockerfile sandbox
```

```bash
docker network create hh-bench
```

```bash
docker build -t hh-sandbox-freehand:0.1.5 -f sandbox/freehand.Dockerfile sandbox
```

`bench.py` creates the network `hh-bench` (internal) when it is missing.

Create the credential files. Git ignores them. Each line is `NAME=value`:

- `sandbox/.env.claude-code`: `CLAUDE_CODE_OAUTH_TOKEN=...` (from `claude setup-token`, uses your Claude
  subscription) or `ANTHROPIC_API_KEY=...` (pay per token).
- `sandbox/.env.freehand`: `ANTHROPIC_API_KEY=...` for Opus and Fable, and `OPENAI_API_KEY=...` for Astra and
  Sol. FreeHand needs API keys here: the ChatGPT sign-in goes through hosts that the proxy blocks.

Then check the connection and the isolation. This test calls no model and costs nothing:

```bash
python3 bench.py smoke
```

## Run

```bash
python3 bench.py run --harness claude-code --model fable --task open_drawer
```

```bash
python3 bench.py run --harness freehand --model astra --task open_drawer
```

Models: `opus`, `fable` (both harnesses), `astra`, `sol` (FreeHand). Tasks: `open_drawer` and `close_drawer`
(compile one skill), and `store_cups` (a whole task: the cups go into the drawer, which ends closed; the agent
decides what to compile, `sandbox/AGENTS.md`, "Do a task").

Options: `--budget` (USD cap per run, default 3), `--fresh` (start with no skills and copy nothing to the
library), `--effort` (FreeHand reasoning effort, default `high`), `--timeout-min` (default 90), `--viewer`
(MuJoCo window of the agent's scene), `--no-promote`.

Credits are limited. Run the free checks first (`bench.py smoke`, the selftests, a scripted run of the task
through the sandbox), then the fewest paid runs, cheapest model first. `bench.py report` shows the total spend.

```bash
python3 bench.py report
```

## What a trial records

All files are in `runs/bench/<harness>/<model>/<task>/<time>/`:

- `transcript.jsonl`: the agent's whole conversation, with cost and turns. FreeHand also keeps its own
  session and model-call log in `freehand-home/`.
- `egress.log`: every connection the agent tried to make to the internet.
- `mcp_calls.jsonl`: every tool call with its arguments, time and result.
- `audit/`: the robot service audit logs, with an image of each motion.
- `work/`: the workspace at the end: `TASK.md`, `controller.py`, `runs.jsonl`, `memory/<task>.md`.
- `hidden/` and `hidden_<skill>.log`: the hidden-seed runs, on the scene where the agent verified each skill.
- `result.json`: the summary, the source of `bench.py report` and of the row in `docs/measurements.csv`.

`runs/` is not in git. To keep a trial for a report, copy its folder somewhere durable.
