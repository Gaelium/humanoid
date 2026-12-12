"""F28 original shot order, selected by matched motions and peak stop force."""
from robot.run import exact_case
from scripts.challenges import store
from scripts.cloth_report import groups


def selection():
    old,high,new=groups("oldpalm highpalm clearpalm").values()
    peak=max(new[:60],key=lambda r:r["metrics"]["guides"]["b"]["stop_N"])
    chosen=[old[9],new[9],high[0],new[0],peak,new[39]]
    captions=["Original wrist / level mop","Relieved wrist / level mop",
              "Drop collision / stick","Relieved wrist / stick","Peak guide reaction / load",
              "Relieved wrist / moved wash cell"]
    assert peak["case"]==31
    assert [r["outcome"] for r in chosen]==["fail","pass","fail","pass","pass","pass"]
    return dict(common={},cases=[dict(exact_case(r),source_id=r["id"],start_label=title)
                                  for r,title in zip(chosen,captions)])


if __name__=="__main__":
    store("armfilm",selection())
