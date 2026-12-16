"""Predeclared diagnostics for the reduced moving-cloth study."""
import numpy as np

from .moving import longest
from .strip_model import DT


def relative(x, ref):
    return float(abs(x-ref)/abs(ref)) if ref != 0. else None


def matching(signal, ref):
    a, b = signal > .001, ref > .001
    both = int((a & b).sum())
    denom = int(a.sum()+b.sum())
    return dict(f1=2.*both/denom if denom else None, resolved=int(b.sum()), matched=both,
                false_touch=int((a & ~b).sum()), missed=int((~a & b).sum()),
                impulse_error=relative(signal.sum(), ref.sum()),
                mae_N=float(np.mean(np.abs(signal-ref))))


def compare(test, ref):
    """Force time series and motion agreement, using the same rigid input."""
    if test.shape != ref.shape or test.shape[1] != 24 or not np.isfinite(test+ref).all():
        raise ValueError("Mismatched observations")
    result = matching(test[:, 0], ref[:, 0])
    result.update(
        load_nrmse=float(np.sqrt(np.mean((test[:, 0]-ref[:, 0])**2))/max(.001, ref[:, 0].mean())),
        shear_error=relative(test[:, 3].sum(), ref[:, 3].sum()),
        edge_delta_mm=float(1.e3*np.max(np.abs(test[:, 14]-ref[:, 14]))),
        body_delta_mm=float(1.e3*np.max(np.abs(test[:, 15]-ref[:, 15]))),
        rise_delta_mm=float(1.e3*np.max(np.abs(test[:, 16]-ref[:, 16]))),
        outer_delta_N=float(np.max(np.abs(test[:, 7]-ref[:, 7]))),
        lost_above_2mN=int(((test[:, 0] <= 1.e-12) & (ref[:, 0] > .002)).sum()))
    return result


def consistent(result, rms, impulse, travel):
    return (result["impulse_error"] is not None and result["shear_error"] is not None
            and result["load_nrmse"] <= rms
            and max(result["impulse_error"], result["shear_error"]) <= impulse
            and max(result["edge_delta_mm"], result["body_delta_mm"], result["rise_delta_mm"]) <= travel
            and result["outer_delta_N"] <= .001)


def summarize(strip, state, obs, old):
    """The historical loads are only used to check the original-node reduction."""
    m = strip.m
    mass = strip._arrays[0]
    forces = np.column_stack((obs[:, 1]+obs[:, 8]+obs[:, 22],
                              obs[:, 2]+obs[:, 9]+obs[:, 23]-m.gravity*mass.sum()))
    momentum = mass@state.sections[:, 2:4]
    balance = float(np.linalg.norm(DT*forces.sum(axis=0)-momentum))
    active = obs[:, 0] > .001
    n = float(obs[:, 0].sum())
    shear = float(obs[:, 3].sum())
    normal_ok = bool(np.min(obs[:, [0, 3, 4, 7, 10, 11, 23]]) >= 0.)
    friction_ok = all(np.all(obs[:, j+3] <= m.face_mu*obs[:, j]+1.e-12) for j in (0, 7))
    valid = bool(normal_ok and friction_ok and balance <= 1.e-10)
    result = dict(
        balance_Ns=balance, normal_ok=normal_ok, friction_ok=bool(friction_ok), valid=valid,
        ticks=len(obs), loaded_ticks=int(active.sum()), top_peak_N=float(obs[:, 0].max()),
        normal_Ns=n*DT, shear_Ns=shear*DT, resist_Ns=float(-DT*obs[:, 1].sum()),
        saturation_fraction=float(obs[:, 4].sum()/n) if n else None,
        shear_utilization=shear/(m.face_mu*n) if n else None,
        loaded_travel_mm=float(1.e3*DT*np.sum(obs[active, 5]/obs[active, 0])),
        closure_travel_mm=float(1.e3*DT*np.sum(obs[active, 6]/obs[active, 0])),
        outer_peak_N=float(obs[:, 7].max()), pair_ticks=int(((obs[:, 0]>=.05) & (obs[:, 7]>=.05)).sum()),
        peak_rise_mm=float(1.e3*obs[:, 17].max()), peak_sink_mm=float(1.e3*obs[:, 18].max()),
        strain=float(obs[:, 19].max()), hinge_rad=float(obs[:, 20].max()), speed_m_s=float(obs[:, 21].max()))
    for j, key in ((14, "edge"), (15, "body")):
        x = obs[:, j]*1000.
        result[key] = dict(inward_mm=float(max(0., x.max())), outward_mm=float(max(0., -x.min())),
                           final_mm=float(x[-1]), inward_20ms=longest(x >= 4.) >= 81,
                           outward_20ms=longest(x <= -4.) >= 81)
    if strip.rule == "nodes":
        match = matching(obs[:, 0], old[:, 0])
        ok = (match["f1"] is not None and match["f1"] >= .80
              and match["impulse_error"] is not None and match["impulse_error"] <= .25
              and max(obs[:, 7].max(), old[:, 1].max()) <= .001)
        result.update(archive=match, archive_aligned=bool(ok))
    return result


def decision(data):
    """One radius at a time. Any failed or missing solve blocks a positive verdict."""
    if len(data) != 7 or not all(r["status"] == "complete" and r["scores"]["valid"]
                                  for r, _ in data.values()):
        return dict(complete=False, advance=False)
    fine = data["stagger48", 60][1]
    time = {k: compare(data[k, 30][1], data[k, 60][1]) for k in ("nodes", "stagger12", "stagger48")}
    dense = compare(data["aligned48", 60][1], fine)
    old = compare(data["nodes", 60][1], fine)
    new = compare(data["stagger12", 60][1], fine)
    time_ok = all(consistent(v, .05, .03, .01) for v in time.values())
    fine_ok = consistent(dense, .10, .05, .01)
    closer = (consistent(new, .12, .05, .01) and new["lost_above_2mN"] == 0
              and 4.*new["load_nrmse"] <= old["load_nrmse"])
    archive_ok = data["nodes", 60][0]["scores"]["archive_aligned"]
    return dict(complete=True, time=time, fine_sensitivity=dense, original=old, candidate=new,
                time_ok=time_ok, fine_ok=fine_ok, closer=closer, archive_aligned=archive_ok,
                advance=bool(time_ok and fine_ok and closer and archive_ok))
