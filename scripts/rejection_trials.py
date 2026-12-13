"""F35d. Retain pauses and finer timing repeats only on solver stops."""
from scripts.face_trials import cases as starts
from scripts.grasp_trials import save


def cases(rows):
    assert [r["initial"] for r in rows]==list(starts())
    selected=[r for r in rows if "solver" in r["events"]]
    if not selected:
        raise ValueError("No velocity stops to investigate")
    for scale in (1,2):
        for r in selected:
            c=r["initial"]
            assert c["accumulation"]=="fixed" and c["mesh"]==[49,65]
            yield dict(c,dt=c["dt"]/scale,observe_rejection=True,face_case=r["case"])


if __name__=="__main__":
    from scripts.cloth_report import groups
    save("rejectstep",{},list(cases(groups("faceaudit")["faceaudit"])))
