"""Cost and time log for reports: one row per measurement in docs/measurements.csv. See docs/MEASUREMENTS.md.

    python measurements.py show                                     # the table, newest last
    python measurements.py claude RUN.jsonl --experiment "..."      # a `claude -p --output-format stream-json` run
    python measurements.py agent runs/<dir>/events.jsonl --experiment "..."   # an agent.py run
    selftest_find.py --record, run_skill.py --verify --record        # add their own rows
"""
import argparse
import csv
import datetime
import json
import os
import socket

HERE = os.path.dirname(os.path.abspath(__file__))
CSV = os.path.join(HERE, "docs", "measurements.csv")
COLUMNS = ("date", "experiment", "component", "backend", "hardware", "model", "runs", "ok", "median_s", "max_s",
           "cost_usd", "turns", "error_cm", "command", "notes")
AGENT_PRICE = dict(inp=8.0, cache_write=10.0, cache_read=0.20, out=40.0)   # agent.PRICE, $ per million tokens


def hardware():
    """Where this runs: $HH_HARDWARE (e.g. "laptop RTX 5060, vanttec-dev"), else the host name."""
    return os.environ.get("HH_HARDWARE") or socket.gethostname()


def append(**row):
    """Add one row; unknown columns are an error, missing ones stay empty."""
    bad = set(row) - set(COLUMNS)
    if bad:
        raise ValueError(f"columnas desconocidas: {sorted(bad)}")
    row.setdefault("date", datetime.date.today().isoformat())
    row.setdefault("hardware", hardware())
    new = not os.path.exists(CSV)
    with open(CSV, "a", newline="") as f:
        w = csv.DictWriter(f, COLUMNS)
        if new:
            w.writeheader()
        w.writerow({k: _fmt(v) for k, v in row.items()})


def _fmt(v):
    return f"{v:.4g}" if isinstance(v, float) else v


def _day(t):
    return datetime.date.fromtimestamp(t).isoformat()


def _where(path):
    """The run file, relative to the repo when it is inside it."""
    full = os.path.abspath(path)
    return os.path.relpath(full, HERE) if full.startswith(HERE + os.sep) else os.path.basename(full)


def claude_run(path):
    """(date, cost $, turns, seconds, model) of a Claude Code stream-json run."""
    for line in open(path):
        d = json.loads(line)
        if d.get("type") == "result":
            models = list((d.get("modelUsage") or {}).keys())
            return (_day(os.path.getmtime(path)), d["total_cost_usd"], d["num_turns"], d["duration_ms"] / 1000,
                    ",".join(models))
    raise ValueError(f"{path} no tiene la línea final 'result' (¿la corrida terminó?)")


def agent_run(path):
    """(date, cost $, turns, seconds, model) of an agent.py run, from its events.jsonl usage."""
    ev = [json.loads(line) for line in open(path)]
    cost, turns, model = 0.0, 0, ""
    for e in ev:
        u = e.get("usage")
        if e.get("role") != "assistant" or not u:
            continue
        turns += 1
        model = e.get("model", model)
        mult = 2.0 if u.get("speed") == "fast" else 1.0
        cost += mult * (u["input_tokens"] * AGENT_PRICE["inp"]
                        + (u.get("cache_creation_input_tokens") or 0) * AGENT_PRICE["cache_write"]
                        + (u.get("cache_read_input_tokens") or 0) * AGENT_PRICE["cache_read"]
                        + u["output_tokens"] * AGENT_PRICE["out"]) / 1e6
    return _day(ev[0]["t"]), cost, turns, ev[-1]["t"] - ev[0]["t"], model


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("show")
    for name in ("claude", "agent"):
        p = sub.add_parser(name)
        p.add_argument("file")
        p.add_argument("--experiment", required=True, help="qué se midió, p. ej. 'pick and place de la lata por MCP'")
        p.add_argument("--component", default="Claude Code + MCP" if name == "claude" else "agent.py")
        p.add_argument("--backend", default="sim")
        p.add_argument("--ok", type=int, help="1 si la tarea salió bien, 0 si no")
        p.add_argument("--notes", default="")
    a = ap.parse_args()
    if a.cmd == "show":
        with open(CSV) as f:
            for r in csv.DictReader(f):
                print(f"{r['date']}  {r['experiment'][:52]:52s} {r['component'][:22]:22s} "
                      f"ok {r['ok'] or '-'}/{r['runs'] or '-'}  {r['median_s'] or '-':>6} s  "
                      f"${r['cost_usd'] or '-'}  {r['error_cm'] and r['error_cm'] + ' cm' or ''}")
        return
    day, cost, turns, seconds, model = (claude_run if a.cmd == "claude" else agent_run)(a.file)
    append(date=day, experiment=a.experiment, component=a.component, backend=a.backend, model=model, runs=1,
           ok="" if a.ok is None else a.ok, median_s=seconds, max_s=seconds, cost_usd=cost, turns=turns,
           command=_where(a.file), notes=a.notes)
    print(f"anotado: ${cost:.3f}, {turns} turnos, {seconds:.0f} s, {model}")


if __name__ == "__main__":
    main()
