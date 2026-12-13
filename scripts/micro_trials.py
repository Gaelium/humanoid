"""Conforming contact refinements, fixed geometry and unprepared household surfaces."""
from scripts.grasp_trials import save


def specimen(pitch,layers,hz):
    return dict(model="shell_pick",task="pinch",mode="M",seed=0,design="packed155",
                device="cuda:0",mesh=[61,46],size=[.24,.18],focus_mm=pitch,window_mm=[38,40],
                density=.3046,modulus=1800.,bend=.00004,friction=.35,radius=.0015,
                pressure=.75,self_collision=True,inspect_faces=True,layers=layers,dt=1./hz,
                center=[-.119,0.] if layers==1 else [0.,0.],axial_damping=88.,face_mu=.78,
                layer_mu=.35,gripper="stepped",cutback=.014,strip_span=.064,opening=.036,
                series=dict(plant="m1",spring="early",speed=.015,opening=.021,force=31.5),
                jaw_wire="three",jaw_tags="a",speed_gate=True,speed_trace=True,observe_gather=True,ramp_s=.5,
                skin=.0006,refit=10,order=2,accumulation="fixed",damping=.35,stiffness=5.e7,
                ee=96 if layers==1 else 68,vf=128,
                start_label="Flat unmarked cotton proxy / ordinary continuous surface")


def probes():
    for pitch,layers,hz in ((4,1,240000),(2,1,240000),(4,2,240000),(2,2,240000),
                            (1,1,768000),(2,1,768000)):
        yield specimen(pitch,layers,hz)


if __name__=="__main__":
    save("micropick",{},list(probes()))
