"""F36n. Orthogonal pressure, space and time changes on the ten shoulder trials."""
from scripts.corner_trials import cases as corner
from scripts.grasp_trials import save


def cases():
    for i,c in enumerate(corner()):
        yield dict(c,dt=1./96000.,order=4 if i>=20 else c["order"])


if __name__=="__main__":
    save("shouldergrid",{},list(cases()))
