"""Measure fresh sequential exchanges in an unchanged authenticated cxpace01 load."""
import json
import sys
import time
from unittest.mock import patch

from . import co_run
from .co_run import JOBS,ROOT,require,sha,inherited
from .feed import save

CONTACT = "ab833b1a3cef0c5654ae9ecde536181eabe216039374153277f4ade60cdd7138"
LEVELS = {"shell":7.,"weave":1.}


def previous(name):
    source = (ROOT/"cx/results/cxdual01_contact.json").read_bytes()
    require(name in LEVELS and sha(source)==CONTACT and "queued-1" in json.loads(source)["candidates"])
    if name=="weave":
        from .coupled_read import checked_control
        checked_control()


class Span:
    """Only fresh exchanges use Watch. Never write to the solver or its state."""
    def __init__(self):
        self.next = 47001
        self.data = {}

    def call(self,original,watch,tick,shell):
        require(self.next==tick<=47200)
        if tick==47001:
            self.data.update(begin=time.time(),start=time.monotonic(),cpu=time.process_time())
        ok = original(watch,tick,shell)
        require(ok,"Invalid numerical feedback")
        if tick==47200:
            self.data.update(end=time.time(),wall_s=time.monotonic()-self.data["start"],
                             cpu_s=time.process_time()-self.data["cpu"])
        self.next += 1
        return ok


def study(key):
    from .pace_work import cloth
    folder = JOBS/"cxdual01"/key
    inherited(folder)
    start = json.loads((folder/"start.json").read_bytes())
    name = start["task"]
    require(start["ratio"]==LEVELS[name] and key.startswith(name+"-"))
    sources = {p:sha((ROOT/"cx"/p).read_bytes()) for p in
               ("COUPLED_LOAD.md","coupled_load.sh","pace_work.py","cuda_wait.py","feed.py")}
    load = cloth("deep8",folder)
    from cxcloth.moving import Watch
    span,original = Span(),Watch.step
    def measured(watch,tick,shell):
        return span.call(original,watch,tick,shell)
    with patch.object(Watch,"step",measured):
        begin = time.time()
        values = load()
        end = time.time()
    require(span.next==47201 and values["exchanges"]==200 and values["shell_steps"]==12000)
    save(folder/"result.json",dict(batch="cxdual01",task=name,source=sources,case="deep8",
         additional_task_rows=0,begin=begin,end=end,fresh=span.data,values=values))
    print(name,"matched fresh",round(200./span.data["wall_s"],2),"exchanges/s",flush=True)


if __name__=="__main__":
    name, = sys.argv[1:]
    if name in LEVELS:
        previous(name)
        with patch.dict(co_run.TASKS,{name:("cx.coupled_load",600.,LEVELS[name])}):
            co_run.launch(name)
    else:
        study(name)
