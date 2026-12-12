"""No prepared cloth contacts. Keep two-layer controls parallel to single layers."""
from scripts.grasp_trials import save,base
from scripts.grip_shells import setup,cases

PROBES=("broad","fixed","roller","toe")


def pressure():
    out=[]
    for center in [(0.,0.),(-.119,0.)]:
        for k in PROBES:
            pos=[.0031,.0042] if not center[0] else list(center)
            out.append(dict(gripper=k,center=pos))
            for s in (-1,1):
                out.append(dict(gripper=k,center=pos,layers=2,shift=[s*.0027,s*.0013]))
    return out


def reference():
    for x in (0.,-.119):
        for k in PROBES:
            # The remaining controls are pre-registered in pinchedge and pinchstep.
            if (x==0. and k in ("broad","fixed")) or (x!=0. and k!="fixed"):
                yield dict(gripper=k,center=[x,0.])
            yield dict(gripper=k,center=[x,0.],layers=2)


if __name__=="__main__":
    common=dict(setup(),refit=5)
    save("singulate",dict(common,layers=2),cases())
    save("hemcheck",dict(common,order=3),pressure())
    save("hemvbd",dict(base(),dt=1/2400,iterations=24,rb=1024),list(reference()))
