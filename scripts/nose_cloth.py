"""Free-layer controls for the same convex general-purpose pad."""
from scripts.grip_shells import save,setup


def pattern():
    for layers in (1,2):
        for center in ([0.,0.],[-.119,0.]):
            yield dict(layers=layers,center=center)


def matrix():
    for a in pattern():
        for arch in ("broad","round","fixed","roller"):
            yield dict(a,gripper=arch)
        yield dict(a,gripper="round",nose_N_m=950.)


def revised():
    for a in pattern():
        for options in ({},{"axial_damping":58.},{"axial_damping":58.,"opening":.030}):
            for k in ("round","broad"):
                yield dict(a,gripper=k,**options)


def loading():
    for x in (0.,-.119):
        for k in ("broad","round"):
            for preload in (1.2,2.4):
                for layer_mu in (.15,.60):
                    yield dict(layers=2,center=[x,0.],gripper=k,preload=preload,layer_mu=layer_mu)


if __name__=="__main__":
    a=dict(setup(),refit=5)
    save("nosecloth",a,list(matrix()))
    b=dict(a,face_mu=.78)
    save("nosebrake",b,list(revised()))
    save("nosedrag",dict(b,axial_damping=58.,opening=.030),list(loading()))
