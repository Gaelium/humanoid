"""Revisit the first matched rim-contact example."""
from scripts.challenges import store
from scripts.cloth_report import groups
from robot.run import exact_case


def input_pair():
    pair=groups("rimretry")["rimretry"][:2]
    assert [r["outcome"] for r in pair]==["fail","pass"]
    assert all(r["seed"]==39067 and r["mode"]=="M" for r in pair)
    return dict(common={},cases=[dict(exact_case(r),source_id=r["id"],start_label=title)
                                 for r,title in zip(pair,("Original sink / 240 mm disc","Moved sink stations / 240 mm disc"))])


if __name__=="__main__":
    store("rimfilm",input_pair())
