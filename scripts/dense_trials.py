"""F36v. Apply a shared 0.833 mm pressure grid on two inertial meshes."""
from scripts.spring_transfer import pinch
from scripts.grasp_trials import save
from scripts.flat_trials import RULES,ranking
from scripts.cloth_report import groups

CONTROLS=(7,18)
PAIRS=((1,21),(3,23),(5,25),(7,27))


def cases():
    source=list(pinch())
    for i in CONTROLS:
        yield source[i]
    for pair in PAIRS:
        for i,q in zip(pair,(12,6),strict=True):
            c=source[i]
            assert c["series"]["spring"]=="middle" and c["jaw_tags"]=="a"
            assert c["matched_case"]==source[pair[0]]["matched_case"]
            assert c["order"]==2 and c["patch_audit"] and c["dt"]==1./96000.
            assert (c["mesh"][0]-1)*q==288 and (c["mesh"][1]-1)*q==216
            yield dict(c,dense_sites=True,order=q)


if __name__=="__main__":
    rows=groups("flatrule")["flatrule"]
    ranking_rows={k:ranking([r["metrics"] for r in rows[j*96:(j+1)*96]]) for j,k in enumerate(RULES)}
    assert min(ranking_rows,key=ranking_rows.get)==("nodes",12)
    save("densepick",{},list(cases()))
