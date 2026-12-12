"""Preselected continuous comparisons for the support, wash and spring tests."""
from robot.run import exact_case
from scripts.challenges import store
from scripts.cloth_report import groups


def select():
    g=groups("meshdrive pairdrive nosewidth stillseat floatcycle")
    fixed=next(r for r in g["stillseat"] if r["seed"]==41066 and r["mode"]=="A")
    spring=next(r for r in g["floatcycle"] if r["seed"]==41066 and r["mode"]=="A"
                and r["initial"]["center_guides"]["b"]["spring"]==680.)
    chosen=[g["meshdrive"][6],g["pairdrive"][45],g["nosewidth"][39],g["pairdrive"][84],fixed,spring]
    captions=["R8 mesh / tube","R8 pair / tube","72 mm R8 / wet disc proxy",
              "104 mm R8 / wet disc proxy","Fixed palm / 1.25 N probe","Floating palm / 1.07 N probe"]
    assert [r["outcome"] for r in chosen]==["fail","pass"]*3
    return dict(common={},cases=[dict(exact_case(r),source_id=r["id"],start_label=title)
                                  for r,title in zip(chosen,captions)])


if __name__=="__main__":
    store("patchfilm",select())
