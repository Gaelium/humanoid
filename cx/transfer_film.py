"""Use the registered two-view EGL replay inside the exclusive postboot GPU supervisor."""
import json
import re
import sys
import time

from .co_report import read
from .co_run import require
from .reference import ROOT,sha


def run(cell,folder):
    from cxcloth import transfer_table,transfer_view
    from cxcloth.coupled_view import OUT
    from robot.ledger import hash_file
    require(cell in transfer_table.ORDER and folder.resolve() == folder and OUT.resolve() == OUT)
    raw = read(ROOT/"cxcloth/results/cxcloth15_full_panel.json")
    panel = json.loads(raw)
    require(panel == transfer_table.panel("full"))
    source = panel["rows"][cell]
    def views():
        return {p for p in OUT.glob(cell+"-full-*") if p.is_dir()}
    before = views()
    start = time.time()
    old = sys.argv
    try:
        sys.argv = ["cxcloth.transfer_view",cell]
        transfer_view.main()
    finally:
        sys.argv = old
    stop = time.time()
    path, = views()-before
    require(path.resolve() == path and re.fullmatch(cell+"-full-[0-9a-f]{32}",path.name))
    receipt = read(path/"verified.json")
    report = json.loads(receipt)
    checked = report["checked"]
    require(checked["frames"] == 449 and checked["matching_scores"]
            and checked["report_sha256"] == source["full"]["sha256"]
            and hash_file(path/"pile.mp4") == report["video_sha256"]
            and hash_file(path/"pile.csv") == report["trace_sha256"])
    return dict(batch="cxcloth15",cell=cell,source=sha(raw),view=path.name,receipt=sha(receipt),
                outcome=source["outcome"],sha256=report["video_sha256"],start=start,stop=stop,
                steps=checked["frames"],unit="rendered frames",additional_task_rows=0)
