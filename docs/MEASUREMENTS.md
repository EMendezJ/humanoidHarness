# Measurements

`docs/measurements.csv` is the cost and time log for reports. It has one row per measurement: an agent run, a
skill verification, or a perception benchmark. It is a table, so you can open it in a spreadsheet or load it
with pandas.

## Columns

- `date`: the day of the run (ISO). Empty when the source did not record it.
- `experiment`: what was measured, in one line.
- `component`: what ran: `agent.py`, `Claude Code + MCP`, `run_skill.py`, `find_objects`, and so on.
- `backend`: `sim`, `fake` or `real`.
- `hardware`: where it ran. Set it with the environment variable `HH_HARDWARE`, else it is the host name.
- `model`: the AI model, or `none` for code with no AI.
- `runs`, `ok`: how many runs, and how many succeeded.
- `median_s`, `max_s`: wall time per run, in seconds. Sim runs faster than real time.
- `cost_usd`: model cost of one run. `0` for compiled skills. Empty for tools that have no model cost.
- `turns`: model turns (agent runs only).
- `error_cm`: the largest 3D position error against the simulator's true position (perception only).
- `command`: the command, or the run log it came from.
- `notes`: anything a reader needs, such as the error injected or a range.

## Add a row

You add rows with `measurements.py`, never by hand. That way the numbers come from the run logs.

1. If you ran an agent through Claude Code with `--output-format stream-json`, run this:

   ```bash
   python measurements.py claude RUN.jsonl --experiment "Claude Code: pick and place of the can" --ok 1
   ```

2. If you ran `agent.py`, run this:

   ```bash
   python measurements.py agent runs/<dir>/events.jsonl --experiment "agent.py: pick and place of the can" --ok 1
   ```

3. If you verified a skill or benchmarked `find_objects`, add `--record` to the command:

   ```bash
   python run_skill.py code/pick_can --verify --scenes lata_vaso,lata_caja --seeds 2 --record
   python selftest_find.py --seeds 3 --seg-host 127.0.0.1 --record
   ```

`python measurements.py show` prints the table.

## What to record

Record a row for each result that a report can use: a cost per task, a time per call, or a success rate. Record
failed runs too, with `--ok 0`, because the failure rate belongs in a report. Leave out the regression test
runs, because they only show that nothing broke.
