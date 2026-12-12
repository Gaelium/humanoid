"""Compare both MuJoCo libraries on the exact same two sets of poses."""
from robot.contact_test import MODES
from robot.ledger import records
from scripts.challenges import store


def settings():
    ref={r["case"]:r for r in records(batch="contactcheck") if r["outcome"]=="fail"}
    cases=[]
    for i in (0,3):
        r=ref[i]
        snap=r["metrics"]["witness"]["worst"]
        pose={k:snap[k] for k in ("q","geom","pad_pose","dish_pose")}
        for strategy in MODES:
            cases.append(dict(scene=r["initial"],pose=pose,source=r["id"],algorithm=strategy,
                              seed=r["seed"],design=r["design"]))
    return dict(common=dict(model="contact_test",task="contact",mode="M",
                            start_label="Static pose perturbations, CPU"),cases=cases)


if __name__=="__main__":
    s=settings()
    store("poseclassic",s)
    store("posenewer",dict(s,runtime="accelerated"))
