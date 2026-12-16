"""CPU-only recovery after a qualified native run falls back. Never signals a worker."""
import hashlib
import json
import math
from pathlib import Path

RATES = (7,5,3,2)
RECEIPT = "f54c813d23c2d44a6aa55de77871f8926800d19740dd653f835a96033151b443"
REPORT = Path(__file__).resolve().parent/"results/cxpace02_native.json"


def check(ok):
    if not ok:
        raise ValueError("Invalid native pacing evidence")


def qualification(raw):
    """A moving head, different mode or successful 1:1 test cannot grant authority here."""
    check(hashlib.sha256(raw).hexdigest()==RECEIPT)
    data = json.loads(raw)
    trial = data["primary"]
    check(data["batch"]=="cxpace02" and not data["whole_run_veto"] and trial["mode"]=="cpu"
          and len(trial["rows"])==16 and trial["approved"]==2 and
          [(s["before"],s["after"],s["passed"]) for s in trial["steps"]]==
          [(7,5,True),(5,3,True),(3,2,True),(2,1,False)])
    return trial


def severity(package,worker):
    if not (0<package<94. and 0<worker<94.):
        raise RuntimeError("Native thermal abort or sensor failure")
    if max(package,worker)>=90.:
        return "veto"
    if package>=85. or worker>=76.:
        return "hot"
    return None


def classify(stats):
    count = stats["samples"]
    med,p95,peak,worker,other = (stats[k] for k in ("median_C","p95_C","peak_C","worker_C","other"))
    high = stats["possible_work_highs"]+stats["suspended_highs"]
    check(type(count) is int and count>=50 and type(high) is int and
          min(stats["possible_work_highs"],stats["suspended_highs"])>=0 and high<=count and
          bool(high)==(peak>=85.) and 0.<med<=p95<=peak and math.isfinite(other) and other>=0.
          and all(stats[k]==0 for k in ("GPU_C","min_free","activity","allocation")))
    status = severity(peak,worker)
    if status:
        return status
    if p95>70.:
        return "hot"
    if count>=1000 and med<=55. and p95<=65. and peak<=82. and worker<=68. and other<=1.25:
        return "cool"
    return "hold"


class Recovery:
    """Consume complete consecutive minutes. Use immediate() on every live sample.

    Both paths use the same rule. Only temperature replay lacks a runtime
    check. The independent running supervisor owns all holds and stops.
    """
    def __init__(self,receipt,*,replay=False):
        self.ceiling = qualification(receipt)["approved"]
        self.replay = replay
        self.ratio = self.ceiling if replay else 7
        self.opening = self.ratio
        self.index = self.streak = self.until = 0
        self.fall = None
        self.veto = False
        self.pending = False

    def _reduce(self,veto):
        self.pending = True
        self.veto |= veto
        now = self.index+1
        if self.ratio!=7:
            if self.fall is not None and now-self.fall<=30:
                self.until = now+30
            self.fall = now
        self.ratio = 7
        self.streak = 0

    def immediate(self,package,worker):
        state = severity(package,worker)
        if state:
            self._reduce(state=="veto")

    def close(self,stats,running_s=None):
        grade = classify(stats)
        check(not self.pending or grade in ("hot","veto"))
        check((self.replay and running_s is None) or
              (not self.replay and running_s is not None and 0.<=running_s<=61.))
        if grade in ("veto","hot"):
            self._reduce(grade=="veto")
        elif (grade=="cool" and not self.veto and self.index+1>self.until and
              self.ratio>self.ceiling and (self.replay or running_s>=3.)):
            self.streak += 1
            if self.streak==5:
                self.ratio = RATES[RATES.index(self.ratio)+1]
                self.streak = 0
        else:
            self.streak = 0
        self.index += 1
        decision = dict(minute=self.index,grade=grade,before=self.opening,after=self.ratio,
                        streak=self.streak,veto=self.veto,wait=max(0,self.until-self.index))
        self.opening = self.ratio
        self.pending = False
        return decision
