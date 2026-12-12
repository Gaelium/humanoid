"""F34k replay both numerical stacks without guessing a sign from a magnitude."""
from scripts.challenges import store
from robot.endcheck import fingerprint
from robot.ledger import records
from scripts.wash_refine import cases


def repeats(name,n):
    passed=sorted([r for r in records(batch=name)
                   if r["outcome"] in ("pass","fail")],key=lambda r:r["case"])
    assert len(passed)==n
    if name=="seriesface":
        passed=[passed[0],passed[3]]
    return [dict(original_sha256=fingerprint(r),repeat_of=r["id"],scenario=r["initial"],
            model="endcheck",task="sink",mode=r["mode"],design=r["design"],seed=r["seed"]) for r in passed]


if __name__=="__main__":
    settings=dict(common={},runtime="accelerated",cpu_rigid=True)
    store("endclassic",dict(common={},cases=repeats("seriesface",18)+repeats("washrelease",12)+
                            repeats("contactstep",16)))
    store("endlib",dict(settings,cases=repeats("contactlib",8)))
    rows=cases()
    store("libstep",dict(settings,cases=[dict(c,narrowphase=mode,depth_check=True,check_brush=True,
                    release_speed=True,signed_center=True) for mode in ("original","tight") for c in rows[4:]]))
