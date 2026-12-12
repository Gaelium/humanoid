"""Generate explicit, matched, reproducible evaluation inputs from registered bounds."""
import argparse
import json
from random import Random

from robot.ledger import ROOT
from robot.run import expand

SCENES=ROOT/"scenes"
MODES=["M","E","A"]


def matched(common,cases):
    assert set(common).isdisjoint({"mode","seed"})
    assert all("mode" not in case for case in cases)
    assert len({case["seed"] for case in cases})==len(cases)
    return dict(common=common,grid=dict(mode=MODES),cases=cases)


def store(name,settings):
    contents=json.dumps(settings,indent=2,ensure_ascii=False)+"\n"
    p=SCENES/(name+".json")
    if p.exists() and p.read_text()!=contents:
        raise ValueError(f"{p} is frozen. Register a new comparison.")
    p.write_text(contents)
    print(p.name,len(expand(settings)),len(contents))


def stroke(kind,seed,count,*,counter=.89,press=.0015,check=True):
    if kind not in ("stick","level","bevel"):
        raise ValueError(kind)
    stick=kind=="stick"
    common=dict(model="stand",task="floor",design="belt",tool="stick" if stick else "swiffer",
                instrument=True,variation=True,linked=True,continuous=True,local_gap=True,
                start_label="Free tool, calibrated station",strategy="drive",swap=True,
                spacing=.42,rail=False,qualify=True,strict=True,check_descent=True,
                grip=.85 if stick else .97,tempo=2 if stick else 2.5,
                rise=0. if kind=="level" else .004,ramp=.04 if kind=="bevel" else 0.,
                down=.002 if stick else .005,check_route=check)
    if stick:
        common.update(probe_force=1.6,check_trigger=True)
    else:
        common.update(stand_down=.0045,align_time=5.1,advance=.16,lead=.85,
                      align_down=.002,park_down=press,counter_yaw=counter,unload_delay=.58)
    cases=[]
    for i in range(seed,seed+count):
        rng=Random(i)
        def pick(a,b):
            return round(rng.uniform(a,b),7)
        d=pick(.028,.036) if stick else pick(.020,.026)
        fields=dict(seed=i,diameter=d,marked_diameter=round(d+pick(-.0004,.0004),7),
                    park_shift=[pick(-a,a) for a in (.015,.015,.0349065)],
                    resistance=pick(2.,dict(stick=15.,level=10.,bevel=5.)[kind]),
                    tire=pick(.58,.76),mu=pick(.62,.88),steering=pick(.09,.15),
                    pole_kg=pick(1.52,1.78) if stick else pick(.34,.42),
                    head_kg=pick(1.43,1.67) if stick else pick(.29,.35))
        if stick:
            fields.update(button_offset=pick(-.020,.020),trigger_k=pick(1200,1700))
        cases.append(fields)
    return matched(common,cases)


def assisted(kind,seed,count):
    g=stroke(kind,seed,count)
    g["common"].update(rail=True,park_angle=.13,forward_limit=.65,
                       surveyed=True,check_lean=True,park_extra=3.,
                       start_label="Passive rail, open hands")
    for c in g["cases"]:
        c["rail_gap"]=round(Random(c["seed"]+203021).uniform(0.,.003),7)
    return g


def clean_pad(seed,count):
    g=json.loads((SCENES/"nominalpad.json").read_text())
    common=g["common"]
    for key in ("mode","cup","depth"):
        del common[key]
    common.update(instrument=True,variation=True,both=True,
                  start_label="Calibrated counter, cup and free pad")
    cases=[]
    for n in range(seed,seed+count):
        rng=Random(n)
        def pick(lo,hi):
            return round(rng.uniform(lo,hi),7)
        cases.append(dict(seed=n,depth=rng.choice([.61,.66]),dz=pick(-.006,.006),
                          drag=pick(.25,.60),spring=pick(220,480),
                          post_shift=[pick(-.006,.006),pick(-.006,.006)],
                          cup=[pick(.565,.635),pick(.321,.335)],
                          sensor_bias=pick(-.35,.35)))
    return matched(common,cases)


def dishwasher(task,seed,count):
    if task not in ("load","unload"):
        raise ValueError(task)
    common=json.loads((SCENES/"softretry.json").read_text())["common"]
    for k in ("mu","drag","spring","latch"):
        del common[k]
    common.update(task=task,inspect=True,descent=.096,variation=True,instrument=True,
                  start_label="Manual sleeve and V tray, one upright disc, closed door")
    cases=[]
    for n in range(seed,seed+count):
        r=Random(n)
        def pick(a,b):
            return round(r.uniform(a,b),7)
        i=n%2
        cases.append(dict(seed=n,radius=(.11,.12)[i],thickness=(.010,.012)[i],mass=(.25,.6)[i],
                           drag=pick(4.,16.),latch=pick(9.,12.),mu=pick(.15,.30),
                           spring=pick(9.75,10.25),dx=pick(-.004,.004),dy=pick(-.003,.003)))
    return matched(common,cases)


def wash(seed,count):
    common=json.loads((SCENES/"valvecheck.json").read_text())["common"]
    del common["mode"]
    common.update(descent=.10,dt=.001,inspect=True,instrument=True,variation=True,
                  start_label="Single disc, brush insert and two V trays, valve off")
    cases=[]
    for n in range(seed,seed+count):
        r=Random(n)
        def pick(a,b):
            return round(r.uniform(a,b),7)
        i=n%2
        cases.append(dict(seed=n,radius=(.11,.12)[i],thickness=(.010,.012)[i],mass=(.25,.6)[i],
                           spring=pick(640.,760.),drag=pick(.18,.30),gap=pick(.0036,.0044),
                           mu=pick(.15,.30),dx=pick(-.004,.004),dy=pick(-.003,.003)))
    return matched(common,cases)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("kind",choices=("stick","bevel","level"))
    p.add_argument("seed",type=int)
    p.add_argument("name")
    p.add_argument("--count",type=int,default=100)
    p.add_argument("--counter",type=float,default=.89)
    p.add_argument("--press",type=float,default=.0015)
    p.add_argument("--rail",action="store_true")
    a=p.parse_args()
    if a.rail:
        store(a.name,assisted(a.kind,a.seed,a.count))
    else:
        store(a.name,stroke(a.kind,a.seed,a.count,counter=a.counter,press=a.press))
