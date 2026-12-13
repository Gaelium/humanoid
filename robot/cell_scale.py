"""F39h. Bracket measurements of tightly spaced commands at the earlier pickup."""
from dataclasses import dataclass
import numpy as np

from .early_fit import evaluate
from .hub_calibration import KNOTS,LOAD,TRAVEL,pair
from .hub_cell import STOPS,TOL,ORIGIN
from .ledger import digest,canonical

SCHEDULES=dict(original=KNOTS,wide=tuple(4.4 if k==3.1 else k for k in KNOTS),
               sparse=tuple(k for k in KNOTS if k!=3.1))
REQUESTS=np.r_[1.07,np.arange(22,631)/20.]
EXTRA=.025


@dataclass(frozen=True)
class Reference:
    schedule:str

    @property
    def knots(self):
        return np.array(SCHEDULES[self.schedule])

    def readings(self,g):
        def table(sign):
            return np.column_stack([pair(g,q+sign*LOAD)+sign*TRAVEL for q in self.knots])
        return table(-1.),table(1.)

    def interpolate(self,lo,hi,values):
        knots=self.knots
        k=np.searchsorted(knots,values)
        assert np.all((k>0)&(k<len(knots)))
        u=(values-knots[k-1])/(knots[k]-knots[k-1])
        return tuple((1.-u)*a[:,k-1]+u*a[:,k] for a in (lo,hi))

    def sweep(self,g,lo,hi):
        # Endpoints are monotone in calibration error even at a knee.
        x,y=self.interpolate(lo,hi,REQUESTS)
        def effort(z):
            return np.array([g.reaction(r) for r in z.T])
        a=effort(x-EXTRA)
        b=effort(y+EXTRA)
        assert np.all(b>=a)
        assert np.all(np.diff(a,axis=0)>=0.) and np.all(np.diff(b,axis=0)>=0.)
        low,high=a.min(axis=1),b.max(axis=1)
        err=np.maximum(REQUESTS-low,high-REQUESTS)
        fraction=err/REQUESTS
        rel=np.interp(REQUESTS,STOPS,TOL)
        misses=(fraction>rel)|(high>36.)
        spacing=(lo[:,1:]-hi[:,:-1]).min(axis=0)
        worst=np.argmax(err)
        relative=np.argmax(fraction)
        curve=np.column_stack((low,high))
        return dict(ramp=dict(count=len(low),knots=self.knots,spacing_um=1000*spacing,
                     max_N=err[worst],at_N=REQUESTS[worst],ratio=fraction[relative],
                     relative_at_N=REQUESTS[relative],peak_N=high.max(),miss_count=misses.sum(),
                     missed_loads=REQUESTS[misses],envelope_N=curve))


def solve(c,row,capture=None):
    ref=Reference(c["schedule"])
    m=evaluate(c,ref)
    flags=[k for k,v in m["misses"].items() if v]
    if m["ramp"]["peak_N"]>36.:
        flags.append("overload")
    asset=dict(source=ORIGIN,profile=c["profile"],radii=m["radii_mm"].tolist(),
               gap=m["gaps_mm"].tolist(),stop=c["stop"],knots=ref.knots.tolist(),
               requests=REQUESTS.tolist(),extra=EXTRA,load_error=LOAD,travel_error=TRAVEL)
    row.update(assets_sha256=digest(canonical(asset).encode()),metrics=m,
               outcome="fail" if flags else "pass",cause="mechanical" if flags else "none",events=flags)
