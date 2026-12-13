"""All selected sink motions with dynamics unchanged and directions monitored."""
import json
from scripts.challenges import store,SCENES


def matrix(classic):
    rows=json.loads((SCENES/"loadedhand.json").read_text())["cases"]
    cases=[dict(rows[i],matched_case=i,direction_check=True) for i in range(168 if classic else 156,180)]
    assert all(c["model"]=="sink" and c["measure_rim"] and c["check_brush"] and c["narrowphase"]=="tight"
               and c["dt"]==.00025 for c in cases)
    return dict(common={},cases=cases)


if __name__=="__main__":
    store("wetclassic",matrix(True))
    store("wetlib",dict(matrix(False),runtime="accelerated",cpu_rigid=True))
    store("wetray",dict(matrix(False),runtime="accelerated",cpu_rigid=True,
                        replaces="wetlib",retain=list(range(8))))
