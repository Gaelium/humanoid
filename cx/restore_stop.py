"""Register the first incomplete forward test without splicing the interrupted history."""
import csv
from io import StringIO
import json

from .co_report import read
from .co_run import require,sha
from .device_restore import END,START,PARENT
from .garment_read import load,jobs


def report():
    n = len(list(PARENT.glob("window-*.json")))
    require(n==START-1 and not (PARENT/"end.json").exists())
    r = next(r for r in jobs("long1","grip") if r["schedule"]["folder"]==PARENT.name)
    raw = read(PARENT/"device.csv")
    require(sha(raw)==r["guard_sha256"] and r["device"]["exit"]!=0)
    final = list(csv.DictReader(StringIO(raw.decode())))[-1]
    require(final["state"]=="abort" and float(final["cpu"])==87. and
            r["schedule"]["stop"]=="package overlap cutoff")
    win = [read(PARENT/f"window-{i:04d}.json") for i in range(1,n+1)]
    require(all(json.loads(x)["minute"]==i for i,x in enumerate(win,1)))
    from .garment_read import FOLDER
    from cxcloth.coupled_setup import fingerprint
    from cxcloth.coupled_log import ACTIVATE,read_block,boundary
    folder = FOLDER/"long1"
    previous = fingerprint(load(folder/"registration.json")["registration"])
    begin = ACTIVATE
    for i in range(30):
        end = boundary(begin)
        _,_,previous = read_block(folder/f"block-{i:04d}.npz",previous,begin,end)
        begin = end
    require(begin==43401 and previous=="ae971800c780f000d3f27b925721f50e01cc704213a0386fcb6f0d6e9cd45d69")
    return dict(batch="cxdual03",through=n,required=[START,END],eligible=False,
                forward_complete=0,chain=previous,restored=r["restored"],saved=begin-ACTIVATE-r["restored"],
                blocks=30,rewind=begin,thermal=final,attempt=r,windows=sha(b"".join(win)),
                additional_task_rows=0)


if __name__=="__main__":
    print(json.dumps(report(),sort_keys=True,indent=2,allow_nan=False))
