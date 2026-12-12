"""Screen all proposed fingertip variants against an identical free, flush specimen."""
from scripts.challenges import store

CONFIGURATIONS=("broad","flex","pinch","toe","fixed","roller","sweep","rake")


def base():
    return dict(model="pickup",task="pinch",design="belt",device="cuda:0",mesh=[25,19],size=[.24,.18],
                density=.3046,modulus=1800.,bend=.00004,friction=.35,radius=.0015,
                pressure=.75,self_collision=True,contact_ke=4000.,contact_kd=.6,
                inspect_faces=True,feedback=True,surface=True,layers=1,dt=1/1200,iterations=12,
                start_label="Unbroken surface  /  Unmarked cotton proxy")


def save(name,common,cases):
    store(name,dict(runtime="accelerated",common=common,cases=cases))


if __name__=="__main__":
    save("pinchpilot",base(),[dict(gripper=k) for k in ("pinch","roller")])
    save("pinchgrid",base(),[dict(gripper=k) for k in CONFIGURATIONS])
