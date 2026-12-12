"""F34i spacing tests across two native MuJoCo libraries, CPU only."""
from scripts.wash_refine import cases,store


def test(algorithm,rows):
    return [dict(c,narrowphase=algorithm,release_speed=True) for c in rows]


if __name__=="__main__":
    poses=cases()
    store("contactstep",dict(common={},cases=test("tight",poses)+test("strict",poses[:4])))
    store("contactnew",dict(common={},cases=test("original",poses[:4])+test("tight",poses[:4]),
                            runtime="accelerated"))

    store("contactlib",dict(common={},cases=test("original",poses[:4])+test("tight",poses[:4]),
                            runtime="accelerated",replaces="contactnew"))
