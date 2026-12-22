"""Audit the independent wheel contact declarations of one first-look side request."""
import json
import os
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

from . import combine, forward, frozen, join_recovery
from .co_run import require
from .reference import ROOT, sha


def compare_xml(first, second):
    def base(xml):
        body, = ET.fromstring(xml).findall("./worldbody/body[@name='base']")
        return list(body.iter())
    a,b = base(first),base(second)
    rows = []
    for x,y in zip(a,b,strict=True):
        require(x.tag == y.tag and x.attrib.keys() == y.attrib.keys())
        rows.extend([x.tag,x.get("name"),k,x.get(k),y.get(k)] for k in x.attrib if x.get(k) != y.get(k))
    return rows


def first_look(index, code):
    import mujoco as mj
    from fable import recover, g7, hardware, world
    require(mj.__version__ == "3.3.7")
    case,scene = join_recovery.request(recover,index,code)
    room = dict(scene)
    room.setdefault("neighbors",[])
    room,events,_ = recover.g9_condition(case,room)
    config = recover.settings(dict(case,mode="A"),room)
    config.update(mode="A", seed=case["seed"])
    plant = recover.Plant(config,room,events,feedback_ms=case["feedback_ms"])
    image = plant.frame()
    seen, _ = recover.estimate(case["task"], recover.registered(plant.camera.cam,0.), image, sides=True)
    require(plant.i == 0 and seen is not None)
    actual = hardware.build(world.settings(case,room),world.stub_plan())[3]
    skill = g7.skill_for(recover.brief(case), seen, {})
    plan = skill.w.xml
    ident = combine.inspect(case,room)[0]
    require(plant.assets == ident["assets"] == sha(actual.encode()))
    return dict(index=index,code=code,actual=ident,plan=combine.robot(plan),environment=room["tire"],
                estimate=seen["tire"],frame=sha(image.astype("<u2").tobytes()),differences=compare_xml(actual,plan))


def main():
    subset = frozen.activate()
    with forward.installed():
        rows = [first_look(i,c) for i,arms in ((9,"smf"),(11,"s")) for c in arms]
    print(json.dumps(dict(subset=subset,rows=rows,dynamics_steps=0),sort_keys=True,indent=2))


if __name__ == "__main__":
    from . import cool
    require(os.sched_getaffinity(0)=={28} and os.getpriority(os.PRIO_PROCESS,0)==15
            and os.environ.get("CUDA_VISIBLE_DEVICES")=="" and Path(sys.prefix)==ROOT/".venv")
    if sys.argv[1:] == ["check"]:
        cool.MODULES += ("cx.side_condition",)
        sys.argv[1:] = ["--light","cx.side_condition","checked"]
        cool.main()
    else:
        require(sys.argv[1:] == ["checked"])
        main()
