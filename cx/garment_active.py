"""Shorten recovery only after one isolated package sample. No authority over stops."""
import sys
from unittest.mock import patch

from . import garment_load
from .garment_rule import Recovery,LEVELS,Window
from .co_run import ROOT,JOBS,Limit,require,sha
from .feed import save

SOURCES = ("garment_active.py","garment_active.sh","garment_rule.py","GARMENT_ACTIVE.md")


class Isolated(Recovery):
    """The reference policy evaluates every poll and mature window first."""
    def __init__(self):
        super().__init__()
        self.previous = None
        self.pending = self.fast = False
        self.need = 2
        self.last_alarm = None

    def sample(self,now,package,worker,paused,gpu,free):
        neighbor = package<=70 and worker<=65 and gpu<=60 and free>=3072
        if self.pending:
            self.fast = neighbor and 0.<now-self.last<=.15
            self.pending = False
        if package>=83 or worker>=72 or gpu>=70 or free<2700:
            self.fast = False
            self.pending = bool(self.previous and now-self.last<=.15 and package>=83 and
                                worker<=65 and gpu<=60 and free>=3072 and
                                (self.last_alarm is None or now-self.last_alarm>1800.)
                                and self.ratio==1. and self.count>=self.wait_until)
            self.need = 2
            self.last_alarm = now
        self.previous = neighbor
        row = super().sample(now,package,worker,paused,gpu,free)
        if row is None:
            return
        if row["n"]<1000 or row["p95"]>70 or row["blocked"]:
            self.fast = self.pending = False
            self.last_alarm = now
        if self.fast and not row["hot"]:
            if not self.cool:
                self.fast = False
            elif self.cool>=self.need:
                self.ratio = LEVELS[min(LEVELS.index(self.ratio)+1,len(LEVELS)-1)]
                self.opening,self.cool,self.need = self.ratio,0,1
                if self.ratio==1.:
                    self.fast = False
                row.update(after=self.ratio,cool=0)
        row.update(isolated=self.fast,checking=self.pending)
        return row


class ActiveWindow(Window):
    def __init__(self,nv,dev,reader,ratio):
        Limit.__init__(self,nv,dev,reader,ratio)
        self.folder = JOBS/"cxdual01"/reader.proc.args[-1]
        self.policy = Isolated()
        require(self.policy.ratio==ratio)
        save(self.folder/"policy.json",dict(name="isolated01",
             files={p:sha((ROOT/"cx"/p).read_bytes()) for p in SOURCES}))


if __name__=="__main__":
    mode,stage,cell,*tail = sys.argv[1:]
    require(mode=="run" and tail in ([],["resume"]))
    with patch.object(garment_load,"Window",ActiveWindow):
        garment_load.launch(garment_load.key(mode,stage,cell,bool(tail)))
