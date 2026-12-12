"""F13r. Same contact decision, compare hardware resistance and settling time."""
from scripts.challenges import store
from robot.run import exact_case
from robot.ledger import records


def trigger(seed):
    name={31098:"tickseat",27020:"stickseat",18047:"seatprobe"}[seed]
    physical=next(exact_case(r) for r in records(batch=name) if r["seed"]==seed and r["mode"]=="E")
    return dict(physical,probe_only=True,integer_sample=True,resample=True,
                contact_record=True,fast_switch=True,probe_s=2.3)


def study():
    rows=[]
    for seed in (31098,27020,18047):
        base=trigger(seed)
        for mode in ["M","E","A"]:
            for options in ({},dict(slide_friction=.14),dict(slide_friction=.07),
                            dict(probe_s=2.5),dict(probe_s=2.7)):
                rows.append(dict(base,mode=mode,**options))
    return dict(common={},cases=rows)


if __name__=="__main__":
    store("touchwait",study())
