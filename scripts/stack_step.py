"""Compare contact sampling and mesh pitch on both ends of the stepped grip."""
from scripts.fold_step import reference
from scripts.grasp_trials import save
from scripts.inspect_grips import entries,copies
from scripts.step_trials import spread,settings

SELECTION=(1,3,4,7,8)
REFINE=({},dict(order=4),dict(mesh=[33,57]))


def refine():
    return [dict(reference("stackpilot",i),dt=1/96000,**edit)
            for edit in REFINE for i in SELECTION]


def shoulder():
    controls=[reference("stepfold",1)]
    controls.extend(settings()|c for c in spread([.078,.087,.096]) if c["gripper"]=="stepped")
    controls.extend(reference("stackpilot",i) for i in (4,8))
    return [dict(c,cutback=d) for c in controls for d in (.010,.014)]


if __name__=="__main__":
    g=entries("stackpilot")
    save("stackstep",{},refine())
    save("stackfilm",{},copies([g[i] for i in (2,3,4,5,7)]))
    save("depthcloth",{},shoulder())
