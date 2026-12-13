"""F43b. Open hems and two free matching cuts with the same hand motion."""
from itertools import product

from scripts import wide_cloth
from scripts.grasp_trials import save
from robot.garment_pattern import CUTS


def base(item,inset,sewn,height):
    c=next(wide_cloth.driven())
    assert c["friction_model"]=="hard" and c["series"]["cartridge"]=="center"
    for key in ("mesh","profiles","matched_case"):
        del c[key]
    x0,x1,y0,y1=CUTS[item][0]
    size=[(x1-x0)*.001,(y1-y0)*.001]
    return dict(c,task="return",model="garment",size=size,item=item,pitch=10,
                diagonal="alternate",sewn=sewn,layers=2,seam_k=80000.,seam_tau=.00004,
                half_span=.088 if item=="tee" else .090,inset=inset,exit_offset=inset-size[0],
                splay=0.,feed=0.,travel=1.4,height=.068,release_height=.010,
                release_shift=0.,press_mm=height,
                start_label="Two unrestrained panels / uninterrupted table / guided motion")


def cases():
    for inset,height,item,sewn in product((.001,.048),(6,3),CUTS,(True,False)):
        yield base(item,inset,sewn,height)


if __name__=="__main__":
    save("garmentlift",{},list(cases()))
    save("garmentslow",{},[dict(c,travel=2.) for c in cases()])
