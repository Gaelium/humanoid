"""F35b. Require an unchanged signed path when adding contact-camera graphics."""
import csv
import json
import sys
from robot.ledger import ROOT,hash_file,atomic
from robot.run import exact_case
from robot.storage import Budget
from scripts.face_trials import cases
from scripts.grasp_trials import save
from scripts.cloth_report import groups

PICKS=(1,3,11,14)


def take(c):
    return dict(c,face_view=True,start_label=f"Drop {c['drop_case']}  /  Guided hands  /  Bare table")


def timing(item,m):
    for k,tag in (("file","sha256"),("trace","trace_sha256")):
        assert hash_file(ROOT/item[k])==item[tag]
    with (ROOT/item["trace"]).open() as f:
        rows=[{k:float(v) for k,v in r.items()} for r in csv.DictReader(f)]
    assert len(rows)==item["frames"]
    for i,d in enumerate(rows):
        assert abs(d["t"]-i/20.)<1.e-6
        if i:
            assert all(d[k]>=rows[i-1][k] for k in ("pick_mm","carry_mm","entered","indent_mm"))
    assert abs(rows[-1]["pick_mm"]-max(m["tracking_mm"]))<2.e-6
    assert abs(rows[-1]["carry_mm"]-max(m["carry_motion_mm"]))<2.e-6
    assert abs(rows[-1]["indent_mm"]-m["jaw_indent_mm"])<2.e-6
    assert rows[-1]["entered"]==sum(x["faces"] for x in m["crossings"])
    first=min((x["cross_ms"] for x in m["crossings"] if x["faces"]),default=-1.)
    assert abs(rows[-1]["first_ms"]-first)<2.e-6
    if first>=0.:
        seen=next(a["t"] for a in rows if a["entered"])
        assert first*.001<=seen<=first*.001+.050001
    else:
        seen=next(a["t"] for a in rows if a["pick_mm"]>12.)
    return seen


def validate(views,lookup,media=False):
    for j,(item,i) in enumerate(zip(views,PICKS,strict=True)):
        a,b=lookup[item["id"]],lookup[item["source"]]
        assert (a["batch"],a["case"],b["batch"],b["case"])==("facefilm",j,"faceaudit",i)
        assert exact_case(a)==take(exact_case(b))
        for k in ("events","interventions","retries","outcome","metrics","assets_sha256"):
            assert a[k]==b[k],(a["id"],k)
        assert item["outcome"]==a["outcome"]=="fail" and item["fps"]==20 and not item["replay"]
        assert item["frames"]==296 and item["seconds"]==14.8
        assert "NVIDIA" in item["renderer"]==a["performance"]["renderer"]
        if media:
            assert item["inspect_s"]==timing(item,b["metrics"])


def inspect():
    g=groups("facefilm faceaudit")
    items=[]
    for j,i in enumerate(PICKS):
        m=json.loads((ROOT/f".local/clips/facefilm-{j:04d}.json").read_text())
        r=g["faceaudit"][i]
        items.append(dict(m,source=r["id"],outcome=r["outcome"],inspect_s=timing(m,r["metrics"])))
    validate(items,{r["id"]:r for rows in g.values() for r in rows},True)
    atomic(ROOT/"evidence/facefilm.json",json.dumps(items,indent=2,sort_keys=True)+"\n")


if __name__=="__main__":
    with Budget().reserve(3_000_000):
        if sys.argv[1:]==["inspect"]:
            inspect()
        else:
            save("facefilm",{},[take(list(cases())[i]) for i in PICKS])
