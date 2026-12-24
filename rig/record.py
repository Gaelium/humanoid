"""Two record formats, both plain JSON.

``run/1``        one finished trial, simulated or real. This is what a simq job returns (or a list of
                 them under "runs", when one plan is executed under several conditions).
``robot-run/1``  the time stream of one trial as JSONL, the same for simulator, mock and arm, so a
                 simulator can replay a real log: header, cmd, read, mark, event, end.

Batch, commit, machine, wall time and worker are added by simq around the job's result and are not
repeated here. Injected errors are for the scorer; they must never reach a controller.
"""
import json
import math
import os

RUN = "run/1"
STREAM = "robot-run/1"
CAUSES = ("none", "seeing", "reaching", "gripping", "carrying", "releasing", "refusing", "controller", "simulation")
REFUSALS = ("no_path", "pose_unreachable", "heading_unreachable", "payload_over_limit", "unsupported_task",
            "not_seen", "other")
CONDITION = ("name", "pos_mm", "low_mm", "zero_mrad", "play_mrad", "mu_scale")
IDENTITY = ("set", "index", "task", "cell", "familiar")
FIELDS = {
    "format": str, "source": str,               # RUN; sim, mock or real
    "request": dict,                            # IDENTITY plus anything needed to find the request again
    "controller": str, "options": dict,         # "known", "camera", ... and its switches
    "body": str, "hand": str, "stepper": str,   # e.g. outboard155, broad, python|c
    "condition": dict,                          # CONDITION
    "executed": bool,
    "delivered_with_touch": (bool, type(None)), # the headline (score/verdict.py). A simulated run must have it; a real or
                                                # mock one may leave it out, and then its headline is "delivered"
    "delivered": bool, "strict": bool,
    "cause": str, "refusal": (str, type(None)), # why the headline was missed, one of CAUSES; one of REFUSALS or None
    "events": list, "event_s": dict,            # scorer events in the order they were raised
    "metrics": dict, "hashes": dict,            # initial, final, path, assets, believed room, true room
    "plan_s": float, "sim_s": float,
    "duration_s": float,                        # of the program. When a simulated run ended is in metrics.end_s
}


def check(r):
    """Return the record, or raise ValueError naming the first problem."""
    for name, kind in FIELDS.items():
        if name not in r:
            if name == "delivered_with_touch" and r.get("source") in ("mock", "real"):
                continue
            raise ValueError(f"Missing field {name}")
        value = r[name]
        if kind is float and isinstance(value, int) and not isinstance(value, bool):
            value = float(value)
        if not isinstance(value, kind):
            raise ValueError(f"{name} is {type(r[name]).__name__}")
    if r["format"] != RUN or r["source"] not in ("sim", "mock", "real"):
        raise ValueError("Unknown format or source")
    for group, names in (("request", IDENTITY), ("condition", CONDITION)):
        missing = [n for n in names if n not in r[group]]
        if missing:
            raise ValueError(f"{group} lacks {missing}")
    if r["cause"] not in CAUSES or r["refusal"] not in (*REFUSALS, None):
        raise ValueError("Unknown cause or refusal")
    if r["executed"] == (r["refusal"] is not None):
        raise ValueError("A run is either executed or refused")
    headline = r.get("delivered_with_touch")
    if headline is None:
        if r["source"] == "sim":
            raise ValueError("A simulated run needs delivered_with_touch")
        headline = r["delivered"]
    if (headline or r["delivered"] or r["strict"]) and not r["executed"]:
        raise ValueError("A refused run cannot succeed")
    if r["strict"] and (r["events"] or not r["delivered"]):
        raise ValueError("Strict means delivered with no event")
    if headline != (r["cause"] == "none"):
        raise ValueError("A cause is named exactly when a run misses the headline")
    json.dumps(r)
    return r


def clean(x):
    """Arrays and numpy scalars to plain JSON. NaN becomes None: strict JSON has no NaN."""
    if hasattr(x, "tolist"):
        x = x.tolist()
    if isinstance(x, dict):
        return {str(k): clean(v) for k, v in x.items()}
    if isinstance(x, (list, tuple)):
        return [clean(v) for v in x]
    if isinstance(x, float) and not math.isfinite(x):
        return None
    return x


class Stream:
    """Writer for ``robot-run/1``. ``raw`` keeps servo ticks so a later zero fit can re-decode a log."""

    def __init__(self, path, header):
        need = {"source", "robot", "controller", "commit"}
        if not need <= header.keys():
            raise ValueError(f"Header lacks {sorted(need - header.keys())}")
        self.f = open(path, "x")
        self.put("header", format=STREAM, **header)

    def put(self, kind, **values):
        self.f.write(json.dumps(dict(kind=kind, **clean(values))) + "\n")

    def command(self, c, raw=None):
        self.put("cmd", t=c.t, q=c.q, jaw={k: [g.open_m, g.force_N] for k, g in c.jaw.items()}, base=c.base,
                 phase=c.phase, raw=raw)

    def reading(self, r, raw=None):
        self.put("read", t=r.t, age=r.age, fresh=r.fresh, q=r.q, load=r.load, jaw=r.jaw, jaw_load=r.jaw_load,
                 wrist_N=r.wrist_N, base=r.base, temp_c=r.temp_c, volts=r.volts, raw=raw)

    def mark(self, t, name):
        self.put("mark", t=t, name=name)

    def event(self, t, name, **detail):
        self.put("event", t=t, name=name, **detail)

    def end(self, t, **outcome):
        self.put("end", t=t, **outcome)
        self.f.close()


def lines(path, tell=print):
    """The rows of a file with one JSON object per line. A line that breaks off in the middle, because the power or the program went, is left out and a sentence says so."""
    rows, lost = [], []
    with open(path, errors="replace") as f:
        for n, text in enumerate(f, 1):
            if not text.strip():
                continue
            try:
                row = json.loads(text)
            except json.JSONDecodeError:
                row = None
            if isinstance(row, dict):
                rows.append(row)
            else:
                lost.append(n)
    if lost:
        tell(f"{path}: line {', '.join(map(str, lost))} breaks off in the middle and is left out. The other {len(rows)} are used.")
    return rows


def append(path, row):
    """One more row, on a line of its own even if the last one lost its end, and on the disk when this returns."""
    with open(path, "ab+") as f:
        if f.tell():
            f.seek(-1, os.SEEK_END)
            if f.read(1) != b"\n":
                f.write(b"\n")
        f.write(json.dumps(row, separators=(",", ":")).encode() + b"\n")
        f.flush()
        os.fsync(f.fileno())


def read_stream(path, tell=print):
    rows = lines(path, tell)
    if not rows or rows[0].get("format") != STREAM:
        raise ValueError(f"{path} is not a {STREAM} log, or its first line is not whole")
    return rows
