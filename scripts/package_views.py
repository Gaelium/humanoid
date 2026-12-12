"""Continuous original simulations selected from F30 and F32 development cases."""
from robot.run import exact_case
from scripts.challenges import store
from scripts.cloth_report import groups

SHOTS=(("packfirst",1,"Mop / yaw case at palm"),("packraise",1,"Mop / high yaw case"),
       ("packremote",1,"Mop / remote yaw clearance"),
       ("tipreach",14,"Unload / 18 mm tip"),("tipreach",0,"Unload / 10 mm tip"),
       ("jawcurrent",0,"Stick / full probe speed"),("jawwork",0,"Stick / low probe voltage"),
       ("jawplan",4,"Wet plate / transfer stopped"))


def selection():
    g=groups(" ".join(dict.fromkeys(x[0] for x in SHOTS)))
    rows=[g[b][i] for b,i,_ in SHOTS]
    assert [not r["events"] for r in rows]==[False,False,True,False,True,False,True,False]
    return dict(common={},cases=[dict(exact_case(r),source_id=r["id"],start_label=title)
                     for r,(_,_,title) in zip(rows,SHOTS,strict=True)])


if __name__=="__main__":
    store("packfilm",selection())
