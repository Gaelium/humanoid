"""F34j one drive on all registered stress cases, plus a brush event witness."""
import json
from scripts.series_arm import matrix,full,expand,store
from scripts.challenges import SCENES


def cases():
    variants=[expand(matrix(depth)) for depth in (None,.014)]
    for row in zip(*variants,strict=True):
        for src in row:
            for motor in ("m1","m6"):
                c=full(src,motor,dt=.00025)
                c["series"]["opening"]=.021
                c.update(narrowphase="tight",depth_check=True)
                if c["model"] in ("cycle","sink"):
                    c.update(measure_rim=True)
                if c["model"]=="sink":
                    c.update(check_brush=True,release_speed=True)
                if c["model"]=="cycle" and c["mode"]=="A":
                    c.update(size_trace=True)
                yield c


def main():
    base=json.loads((SCENES/"contactstep.json").read_text())["cases"][5]
    store("brushcheck",dict(common={},cases=[dict(base,check_brush=True,depth_check=True)]))
    store("loadedhand",dict(common={},cases=list(cases())))


if __name__=="__main__":
    main()
