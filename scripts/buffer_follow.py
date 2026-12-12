"""Select only after the complete near-stop trial matrix is available."""
from scripts.buffer_trials import CASES,store,outboard
from scripts.standstill import vetoes
from scripts.cloth_report import groups
from robot.run import expand


def select():
    a=groups("clearpalm endload")
    base=a["clearpalm"]
    ref=max(base[i]["metrics"]["guides"]["b"]["stop_N"] for i in CASES)
    ranks=[]
    rows=a["endload"]
    assert len(rows)==36
    for j in range(4):
        cells=rows[j*9:(j+1)*9]
        spring=cells[0]["initial"]["center_guides"]
        assert all(r["initial"]==dict(base[i]["initial"],center_guides=spring) for i,r in zip(CASES,cells))
        data=[r["metrics"]["guides"]["b"] for r in cells]
        peak=max(v["combined_N"] for v in data)
        travel=max(v["peak_mm"] for v in data)
        if peak<ref and not any(r["events"] for r in cells) and not any(v["stop_N"] or v["stop_ms"] for v in data):
            ranks.append((peak,travel,j,spring))
    if not ranks:
        raise ValueError("No guide cleared every limit")
    return min(ranks)[-1]


def matrix(spring):
    s=outboard()
    s["grid"]["center_guides"]=[spring]
    return s


def switches(spring):
    s=vetoes()
    s["common"].update(matrix(spring)["common"],probe_force=1.07,center_guides=spring)
    return s


def rates(spring):
    controls=expand(outboard())[:60]
    return dict(common={},cases=[dict(controls[i],center_guides=g,dt=h)
              for i in (31,35,1) for h in (.0005,.00025)
              for g in (controls[i]["center_guides"],spring)])


if __name__=="__main__":
    spring=select()
    print(spring)
    store("springarm",matrix(spring))
    store("springfault",switches(spring))
    store("springstep",rates(spring))
