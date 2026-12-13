"""F36y. Re-run the complete reference set on the dense-contact source."""
import json

from robot import ledger
from robot.snapshot import snapshot
from robot.storage import Budget
from scripts import dense_trials
from scripts.challenges import SCENES
from scripts.grasp_trials import save

BATCH="pressrepeat"
DENSE=(8,9)


def cases():
    yield from dense_trials.pinch()
    dense=list(dense_trials.cases())
    for k in DENSE:
        yield dense[k]


def freeze():
    config=ledger.ROOT/"evidence/configs"
    base=json.loads((config/"earlycloth.json").read_text())
    target=json.loads((config/"densepick.json").read_text())
    assert target["code_sha256"]==base["code_sha256"]
    assert target["environment"]==base["environment"]
    settings=json.loads((SCENES/(BATCH+".json")).read_text())
    if not (config/(BATCH+".json")).exists():
        assert ledger.code_hash()==target["code_sha256"]
    assert ledger.environment(settings)==target["environment"]
    ledger.context(BATCH,settings,frozen=True,verify_source=snapshot)
    actual=json.loads((config/(BATCH+".json")).read_text())
    assert actual["code_sha256"]==target["code_sha256"]


if __name__=="__main__":
    import sys
    with Budget().reserve(24_000_000):
        data=list(cases())
        assert len(data)==30
        save(BATCH,{},data)
        if "--freeze" in sys.argv:
            freeze()
