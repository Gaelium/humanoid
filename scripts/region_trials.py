"""F35g. Only repeat the two F35f stops. Keep both the proposal and pre-step energy."""
from scripts.grasp_trials import save
from scripts.cloth_report import groups


def cases(rows):
    assert len(rows)==2 and all(r["metrics"]["prediction"]["vertex"]==195 for r in rows)
    return [dict(r["initial"],watch_contact=True) for r in rows]


if __name__=="__main__":
    save("edgeseats",{},cases(groups("edgework")["edgework"]))
