"""Do the time-step comparison before applying a trigger speed to the full matrix."""
from scripts.cloth_report import groups
from scripts.rack_times import LIMITS,probes,timed,store


def select():
    data=groups("jawtouch")["jawtouch"]
    assert [r["initial"] for r in data]==probes()
    def rank(rows):
        return max(r["metrics"]["early_fast_mm"] for r in rows),-rows[0]["initial"]["probe_cap"]
    blocks=[[r for r in data if r["initial"]["probe_cap"]==cap] for cap in LIMITS]
    choices=[g for g in blocks if g and all(not r["events"] for r in g)]
    return -min(map(rank,choices))[1]


def check():
    cap=select()
    return [dict(c,dt=dt) for dt in (.0005,.00025) for c in probes() if c["probe_cap"] in (.79,cap)]


def apply(c,cap):
    return dict(c,probe_cap=cap) if c.get("probe_force") else c


def carried():
    cap=select()
    return [apply(c,cap) for c in timed() if c.get("probe_force")]


if __name__=="__main__":
    print(select())
    store("jawrefine",dict(common={},cases=check()))
    store("jawwork",dict(common={},cases=carried()))
