"""F37e. Record both sides of each observed failure on their original clocks."""
import csv
import json
import sys

from robot.ledger import ROOT,hash_file,atomic
from robot.storage import Budget
from robot.run import exact_case
from scripts.cloth_report import groups
from scripts.challenges import SCENES,store

SHOTS=(("loadedhand",173,"Assisted wash / full face / M6",(14.25,52.10)),
       ("loadedhand",175,"Assisted wash / stepped face / M6",(14.25,52.10)),
       ("stempilot",0,"Assisted unload / 151 mm reach / M6",(69.65,)),
       ("stempilot",1,"Assisted unload / 155 mm reach / M6",(69.40,)))


RIM=(("reachrack",33,"Assisted unload / aim 24 mm / M6",(69.50,)),
     ("rimtarget",1,"Assisted unload / aim 28 mm / M6",(69.50,)))


DRIFT=(("wirerack",3,"Assisted load / M6 / 4 kHz",(75.,80.50)),
       ("wirefine",39,"Assisted load / M6 / 8 kHz",(75.,80.50)),
       ("rimdrift",8,"Unload / M6 / ideal communication",(68.30,68.35,69.65)),
       ("wirerack",35,"Unload / M6 / three buses",(68.30,68.35,69.65)))

SETS={"loadedfilm":SHOTS,"targetfilm":RIM,"driftfilm":DRIFT}


def prepare(c,title):
    assert c["mode"] in ("M","E","A") and c["series"]["plant"]=="m6"
    return dict(c,drive_view=True,start_label=title)


def select(shots=SHOTS):
    return dict(common={},cases=[prepare(json.loads((SCENES/(n+".json")).read_text())["cases"][i],title)
                                  for n,i,title,_ in shots])


def validate(views,lookup,media=False,batch="loadedfilm"):
    shots=SETS[batch]
    assert len(views)==len(shots)
    for i,(item,(name,idx,title,times)) in enumerate(zip(views,shots,strict=True)):
        a,b=lookup[item["id"]],lookup[item["source"]]
        assert (a["batch"],a["case"],b["batch"],b["case"])==(batch,i,name,idx)
        expected={"loadedfilm":"E","targetfilm":"A","driftfilm":"M" if i<2 else "A"}
        assert b["mode"]==expected[batch]
        if batch=="driftfilm":
            assert b["initial"]["matched_case"]==(111 if i<2 else 143)
            assert b["events"]==(["slip"] if i in (1,2) else [])
            assert times[0]-.05<b.get("event_s",{}).get("slip",times[0])<=times[0]
        assert exact_case(a)==prepare(exact_case(b),title)
        assert all(a[k]==b[k] for k in ("events","event_s","outcome","metrics","assets_sha256"))
        assert item["outcome"]==a["outcome"] and not item["replay"] and item["fps"]==20
        assert item["frames"]==round(item["seconds"]*20)
        assert abs(item["seconds"]-a["metrics"]["duration_s"])<=.051
        assert item["inspect_s"]==list(times)
        if "graphics" in a:
            graphics=a["graphics"]
            assert graphics["samples"]==item["frames"] and graphics["peak_process_mib"]>0
            assert "NVIDIA" in graphics["renderer"]==item["renderer"]
            assert graphics["min_free_mib"]>=1280. and graphics["peak_temperature_c"]<85
        if media:
            for k,tag in (("file","sha256"),("trace","trace_sha256")):
                assert hash_file(ROOT/item[k])==item[tag]
            with (ROOT/item["trace"]).open() as f:
                rows=list(csv.DictReader(f))
            assert len(rows)==item["frames"]
            assert all(abs(float(rows[round(t*20)]["t"])-t)<1.e-5 for t in times)
            m=a["metrics"]
            last=rows[-1]
            assert abs(float(last["slider"])-m["jaw_drive"]["b"]["slider_mm_s"])<1.e-6
            if a["initial"]["model"]=="sink":
                assert abs(float(last["brush_max"])-max(m["brush_peak_N"]))<1.e-6
            else:
                assert abs(float(last["bound"])-m["rim"]["bound_mm"])<1.e-6


def inspect(batch="loadedfilm"):
    shots=SETS[batch]
    g=groups(" ".join(sorted({batch,*(q[0] for q in shots)})))
    views=[]
    for i,(name,idx,title,times) in enumerate(shots):
        meta=json.loads((ROOT/f".local/clips/{batch}-{i:04d}.json").read_text())
        views.append(dict(meta,source=g[name][idx]["id"],outcome=g[batch][i]["outcome"],inspect_s=list(times)))
    validate(views,{r["id"]:r for rows in g.values() for r in rows},media=True,batch=batch)
    atomic(ROOT/f"evidence/{batch}.json",json.dumps(views,sort_keys=True,indent=2)+"\n")


if __name__=="__main__":
    with Budget().reserve(3_000_000):
        if sys.argv[1:]==["drift","inspect"]:
            inspect("driftfilm")
        elif sys.argv[1:]==["drift"]:
            store("driftfilm",select(DRIFT))
        elif sys.argv[1:]==["inspect"]:
            inspect()
        elif sys.argv[1:]==["rim","inspect"]:
            inspect("targetfilm")
        elif sys.argv[1:]==["rim"]:
            store("targetfilm",select(RIM))
        else:
            store("loadedfilm",select())
