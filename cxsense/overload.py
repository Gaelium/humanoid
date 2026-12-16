"""Observation-only overload flag and offline scoring for the mobile camera study."""
import numpy as np


def saturated(position, applied, resolution, kp, peak):
    """A persistent same-direction static demand while an output hardly moves.

    Input columns are the two lifts and four horizontal arm axes. Outputs
    are held after the first alarm. There is deliberately no automatic reset.
    """
    q, ctrl, step, gain, limit = (np.asarray(v, float) for v in
                                 (position, applied, resolution, kp, peak))
    if (q.ndim!=2 or q.shape[1]!=6 or len(q)<2 or ctrl.shape!=q.shape
            or not all(v.shape==(6,) and np.all(v>0.) for v in (step,gain,limit))
            or not all(np.isfinite(v).all() for v in (q,ctrl,step,gain,limit))):
        raise ValueError("Missing or invalid arm data")
    demand = (ctrl-q)*gain
    signs = np.sign(demand)*(np.abs(demand)>=limit)
    blocked = ((signs[1:]*signs[:-1]>0) & (np.abs(np.diff(q,axis=0)) <= 2.*step+1.e-12))
    return np.maximum.accumulate(np.r_[False,blocked.any(axis=1)])


def collision(alarm, contact):
    if alarm is None:
        return "absent" if contact is None else "missed"
    if contact is None:
        return "false"
    return "early" if alarm < contact else "timely" if alarm <= contact+.250 else "late"


def ingredients(p, latch, optical):
    motion, stop, depth = (np.asarray(v) for v in (p,latch,optical))
    if (motion.shape!=stop.shape or motion.shape!=depth.shape or motion.ndim!=1
            or any(v.dtype != np.bool_ for v in (motion,stop,depth))
            or not len(stop) or np.any(stop[:-1] & ~stop[1:])):
        raise ValueError("Unmatched evidence or latch cleared")
    return dict(P=motion, Camera=depth, PC=motion|depth, PL=motion|stop, PLC=motion|stop|depth)


def scores(holds, displacement):
    d = np.asarray(displacement)
    if (d.shape!=holds.shape or not np.isfinite(d).all() or d.min()<0.
            or holds.dtype!=np.bool_):
        raise ValueError("Incomplete reference")
    moving = d>=.004
    missed = moving & ~holds
    return dict(missed=int(missed.sum()), quiet_holds=int((~moving & holds).sum()),
                worst_mm=round(1000.*float(d[missed].max(initial=0.)),5))


def summarize(rows):
    requests = sorted(set(r["request"] for r in rows))
    moving = sum(r["moving"] for r in rows)
    windows = sum(r["windows"] for r in rows)
    if not 0 < moving < windows:
        raise ValueError("Moving and quiet conditions needed")
    quiet = windows-moving
    N = len(requests)
    draw = np.random.default_rng(9464).integers(N,size=(10000,N))
    latch = any(r["alarm"]=="timely" for r in rows) and all(
        r["alarm"] in ("absent","timely") for r in rows)
    out = {}
    for name in ("P","Camera","PC","PL","PLC"):
        stats = [r["scores"][name] for r in rows]
        total = dict(worst_mm=max(s["worst_mm"] for s in stats),
                     tapes_missed=sum(s["missed"]>0 for s in stats))
        for k in ("missed","quiet_holds"):
            sizes = []
            for req in requests:
                group = [r for r in rows if r["request"]==req]
                den = sum((r["moving"] if k=="missed" else r["windows"]-r["moving"]) for r in group)
                sizes.append((den,sum(r["scores"][name][k]-r["scores"]["P"][k] for r in group)))
            a = np.asarray(sizes,float)
            sample = a[draw].sum(axis=1)
            sample = sample[sample[:,0]>0]
            total[k] = sum(s[k] for s in stats)
            delta = a.sum(axis=0)
            total[k+"_vs_P"] = dict(delta_pp=round(float(100*delta[1]/delta[0]),4),
                                    request95_pp=np.quantile(100*sample[:,1]/sample[:,0],
                                                            [.025,.975]).round(4).tolist(),
                                    draws=len(sample))
        total["advance"] = (not total["missed"] and 10*total["quiet_holds"]<=quiet
                            and ("L" not in name or latch))
        out[name] = total
    return dict(windows=windows,moving=moving,quiet=quiet,policies=out,
                latch_pass=latch,requests=N)
