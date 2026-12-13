"""Uncut complete attempts. The selection covers every nominal rigid action."""
import csv
import json
import math
import sys

import numpy as np

from robot import home_layout as layout
from robot.ledger import ROOT,atomic,hash_file
from robot.run import exact_case
from scripts.challenges import store
from scripts.cloth_report import groups

INPUTS={"parkview":"parkcup parkrest",
        "unseenfilm":"homesone homestwo homesthree homesfour homesfive",
        "retryfilm":"bumpblock bumpseek",
        "homefilm":"homeexec","trayfilm":"kitchen trayclear traytip","routefilm":"roomroute",
        "endfilm":"stowroute shortstow rimreach rimpath lipstart landseat landrooms",
        "twinfilm":"twintray twinhome twinrooms","sightfilm":"sightmove","sidefilm":"sightmove sidescan"}


def selected(name,g):
    if name=="unseenfilm":
        from scripts.held_report import selected as unseen
        return unseen(g)
    if name=="parkview":
        pilot,=g["parkcup"]
        z=g["parkrest"]
        longest=max(z,key=lambda r:r["performance"]["parked_depth_s"]+r["performance"]["route_s"][-1])
        return [pilot,longest]
    if name=="retryfilm":
        from scripts.recovery_report import selected as retry
        return retry(g)
    if name=="homefilm":
        z=g["homeexec"][2:]
        assert tuple(r["initial"]["task"] for r in z)==layout.FULL
        assert all(r["mode"]=="E" for r in z)
        return z
    if name=="trayfilm":
        return [g[k][i] for i in (2,0) for k in ("kitchen","trayclear","traytip")]
    if name=="routefilm":
        # First paired executable block and cupboard recoveries, first shelf conflict.
        z=g["roomroute"]
        assert [z[i]["initial"]["task"] for i in (22,34,36)]==["block","cupboard","shelf"]
        return [z[i+j] for i in (22,34,36) for j in (0,60)]
    if name=="endfilm":
        # E comparison at the same stem and scoop, bowl and plate. Keep the novel plate failure.
        spoon=[g[b][i] for b,i in (("stowroute",19),("shortstow",19),("rimreach",11))]
        bowl=[g[b][i] for b,i in (("rimpath",15),("lipstart",7),("landseat",10),("landseat",11))]
        assert all(r["mode"]=="E" and r["initial"]["task"]=="spoon" for r in spoon)
        assert all(r["mode"]=="E" and r["initial"]["task"]=="bowl" for r in bowl)
        return [*spoon,*bowl,g["landseat"][15],g["landrooms"][5]]
    if name=="twinfilm":
        kitchen=g["twintray"][2]
        assert kitchen["mode"]=="E" and kitchen["initial"]["dt"]==.00025
        core=[s for s in g["twinhome"] if s["mode"]=="E"]
        assert tuple(s["initial"]["task"] for s in core)==layout.FULL
        changes=g["twinrooms"]
        def varied(task,cell):
            same=[s for s in changes if s["initial"]["task"]==task and s["metrics"]["executed"]]
            return next((s for s in same if s["initial"]["cell"]==cell),same[0])
        extras=[varied("plate","both"),varied("rack","both"),varied("handoff","both"),varied("shelf","room")]
        miss=next(s for s in changes if s["events"] and s["metrics"]["executed"])
        if miss not in extras:
            extras.append(miss)
        return [kitchen,*core,*extras]
    if name=="sidefilm":
        from scripts.side_report import selected as sides
        return sides(g)
    if name=="sightfilm":
        from scripts.sight_report import selected as sight
        return sight(g["sightmove"])
    raise ValueError(name)


def inspect(name,g,media=False,write=False):
    items=[]
    directory=ROOT/"evidence"/(name+".json")
    for i,(src,r) in enumerate(zip(selected(name,g),g[name],strict=True)):
        assert exact_case(r)==exact_case(src)
        for key in ("assets_sha256","metrics","events","event_s","outcome","retries"):
            assert r[key]==src[key],(r["id"],key)
        perf=r["graphics"]
        assert "NVIDIA" in perf["renderer"] and perf["peak_process_mib"]>0.
        assert perf["peak_temperature_c"]<85 and perf["min_free_mib"]>=1280.
        if write:
            item=json.loads((ROOT/f".local/clips/{name}-{i:04d}.json").read_text())
        else:
            item=json.loads(directory.read_text())[i]
        m=r["metrics"]
        t=m["duration_s"] if "actions" in m else m["time_s"] if "time_s" in m else m["program"]["time_s"]
        n=math.ceil(20*t-1e-6)
        assert item["id"]==r["id"] and item["fps"]==20 and not item["replay"]
        assert item["frames"]==n==perf["samples"] and item["seconds"]==n/20.
        assert item["renderer"]==perf["renderer"]
        more=dict(source=src["id"],outcome=r["outcome"],version=r["revision"],
                  input_mode=r["mode"],task=r["initial"]["task"],final_state=m["final_sha256"])
        if not write:
            for k,value in more.items():
                assert item[k]==value
        if media or write:
            for k in ("file","trace"):
                assert hash_file(ROOT/item[k])==item["sha256" if k=="file" else k+"_sha256"]
            with (ROOT/item["trace"]).open() as f:
                rows=list(csv.DictReader(f))
            np.testing.assert_allclose([float(a["t"]) for a in rows],np.arange(n)/20.,rtol=0.,atol=1e-8)
            items_seen=list(dict.fromkeys(a["article"] for a in rows))
            expected=[a["item"] for a in m["actions"]] if "actions" in m else [r["initial"]["task"]]
            assert items_seen==expected
            assert all("phase" in a and a["phase"] for a in rows)
        items.append(dict(item,**more))
    if write:
        atomic(directory,json.dumps(items,indent=2,sort_keys=True)+"\n")
    return items


if __name__=="__main__":
    name=sys.argv[1]
    if "--verify" in sys.argv:
        z=inspect(name,groups(INPUTS[name]+" "+name),True,True)
        print(len(z),sum(r["frames"] for r in z),"verified original frames")
    else:
        store(name,dict(common={},cases=[exact_case(r) for r in selected(name,groups(INPUTS[name]))]))
