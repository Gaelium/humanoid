"""F34d selection and identical-clock finer integrations."""
from scripts.series_release import PICKS,tests,store
from scripts.cloth_report import groups


def select():
    rows=groups("seriesopen")["seriesopen"]
    assert [r["initial"] for r in rows]==list(tests())
    blocks=[rows[i:i+4] for i in range(0,16,4)]
    assert all(len(b)==len(PICKS) for b in blocks)
    def key(block):
        missed=sum(bool(r["events"]) for r in block)
        if not missed:
            return 0,0.
        return missed,max(r["metrics"]["separation"]["slider_mm_s"] for r in block)
    best=min(blocks,key=key)
    return blocks[0]+best


if __name__=="__main__":
    chosen=select()
    print([r["case"] for r in chosen])
    store("openstep",dict(common={},cases=[dict(r["initial"],dt=.00025) for r in chosen]))
