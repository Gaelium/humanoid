"""F35f. Same failed starts, now with initial and proposed kinetic work."""
from scripts.grasp_trials import save
from scripts.cloth_report import groups


def cases(rows):
    assert len(rows)==2 and all(r["metrics"]["prediction"]["vertex"]==195 for r in rows)
    return [dict(r["initial"],watch_vertex=195) for r in rows]


if __name__=="__main__":
    save("edgework",{},cases(groups("rejectstep")["rejectstep"]))
