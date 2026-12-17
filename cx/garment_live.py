"""Reduced ceiling following the second thermal observation on short1."""
import sys
from unittest.mock import patch

from . import garment_load
from .garment_rule import Recovery,LEVELS,Window
from .co_run import ROOT,JOBS,Limit,require,sha
from .feed import save

SOURCES = ("garment_live.py","garment_live.sh","garment_rule.py","GARMENT_LIVE.md")


class Steady(Recovery):
    def __init__(self):
        super().__init__()
        self.ratio = self.opening = 2.

    def sample(self,now,package,worker,paused,gpu,free):
        previous = self.ratio
        row = super().sample(now,package,worker,paused,gpu,free)
        if row is None:
            return
        rising = row["median"]>55 or row["p95"]>63
        if rising:
            # A warning or an existing downshift already made the stronger decision.
            slower = LEVELS[max(0,LEVELS.index(previous)-1)]
            self.ratio = max(self.ratio,slower)
            self.cool = self.warm = 0
        self.ratio = self.opening = max(self.ratio,2.)
        row.update(after=self.ratio,rising=rising,cool=self.cool,warm=self.warm)
        return row


class SteadyWindow(Window):
    def __init__(self,nv,dev,reader,ratio):
        Limit.__init__(self,nv,dev,reader,ratio)
        self.folder = JOBS/"cxdual01"/reader.proc.args[-1]
        self.policy = Steady()
        require(self.policy.ratio==ratio)
        save(self.folder/"policy.json",dict(name="steady01",
             files={p:sha((ROOT/"cx"/p).read_bytes()) for p in SOURCES}))


def launch(code):
    module = garment_load.co_run
    garment_load.allow(code)
    mode,stage,cell,resume = garment_load.decode(code)
    require(mode=="run")
    limit = 6000. if stage=="grip" else 12000.
    with patch.dict(module.TASKS,{code:("cx.garment_load",limit,2.)}),patch.object(module,"Limit",SteadyWindow):
        module.launch(code)


if __name__=="__main__":
    mode,stage,cell,*tail = sys.argv[1:]
    require(mode=="run" and tail in ([],["resume"]))
    launch(garment_load.key(mode,stage,cell,bool(tail)))
