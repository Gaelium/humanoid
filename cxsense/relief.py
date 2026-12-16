"""Pre-grasp simulation variants of the cxbrake02 sender. No new sensing channels."""
import numpy as np

from . import drive_alarm, response
from .rolling_store import require

WRISTS = np.array([3,4,5,9,10,11])
VARIANTS = (("Braked","Proximal"),("Slow","Settle"),("Slow","Proximal"))
TASKS = {"park","acquire","pair","slip","lift","reorient","place","release"}


class Slow(response.Event):
    def observe(self,q,u):
        self.positions.append(q.copy())
        self.words.append(u.copy())
        if len(self.positions)<9:
            return False
        slow,_ = drive_alarm.demand(np.asarray(self.positions),np.asarray(self.words),*self.model)
        return bool(slow[-1].any())


class Proximal(response.Remote):
    def __init__(self,policy,*args):
        require(policy=="Proximal","Use the registered proximal policy")
        super().__init__("Settle",*args)

    def sender(self,tick,request):
        if self.alarm is not None and tick==self.alarm+5:
            require(self.previous is not None,"Missing reference")
            # Same distal goal hold as Freeze. The six proximal targets use Settle.
            self.observed[WRISTS] = self.previous.joints[WRISTS]
        return super().sender(tick,request)


def loads(series,first):
    values = np.asarray(series)[first:]
    require(values.ndim==2 and values.shape[1]==2 and len(values)>=200 and values[0,0]>0
            and np.isfinite(values).all() and np.all(values>=0)
            and np.all(values[values[:,0]==0,1]==0),"Incomplete disallowed-force history")
    return dict(first_s=response.force_window(values,0),
                remaining=dict(peak_N=float(values[:,1].max()),
                               impulse_Ns=float(values[:,1].sum()*.005),
                               contact_ms=int(5*np.count_nonzero(values[:,0]))))


def compare(base,row):
    require(base["samples"]==row["samples"] and row["delivery_ms"]>=45 and row["credited"]==0
            and base["contacts_ms"]["first"]==row["contacts_ms"]["first"]
            and row["alarm_ms"]>=row["contacts_ms"]["first"],"Unmatched or premature reaction")
    faults = sorted(set(row["events"])-TASKS-{"collision"})
    changes = {}
    for k in ("first_s","remaining"):
        before,after = base["loads"][k],row["loads"][k]
        changes[k] = dict(impulse_Ns=after["impulse_Ns"]-before["impulse_Ns"],
                          peak_N=after["peak_N"]-before["peak_N"],
                          contact_ms=after["contact_ms"]-before["contact_ms"])
    return dict(changes=changes,machine_faults=faults,
                extra=sorted(set(row["events"])-set(base["events"])),
                removed=sorted(set(base["events"])-set(row["events"])),
                eligible=not faults and all(c["impulse_Ns"]<0 and c["peak_N"]<=0
                                            for c in changes.values()))
