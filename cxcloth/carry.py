"""Read-only independent check of the full two-way pile trial from saved data."""
import argparse
import json
import math
import os

import numpy as np

from .access import HERE, digest
from .coupled_audit import check_closure, check_motion, check_observation
from .coupled_frames import scene
from .coupled_log import read_block
from .coupled_setup import CELLS, ROOT, serial
from .reaction import journal

FIRST, LIFT, END = 37519, 47200, 71720


def required(condition, check):
    if not condition:
        raise ValueError("Full pickup audit failed at "+check)


def equal(actual, expected, check):
    required(math.isclose(actual, expected, abs_tol=1.e-10, rel_tol=1.e-11),check)


def test_limits(m, indent_mm):
    """Evaluate reported scalars independently, retaining every bound violation."""
    if not all(math.isfinite(m[k]) for k in (
            "dock_mm", "bite", "carry", "held", "hold_mm", "raised", "slip_mm", "lower_N",
            "lower_lift_mm", "lower_drag_mm", "tail_N", "end_gap_mm", "retreat_mm", "settle_m_s",
            "peak_strain", "indent_mm", "min_z_mm", "airborne_min_mm")):
        raise ValueError("Missing or nonfinite measurement")
    checks = dict(park=m["dock_mm"]<=15., acquire=m["bite"]>=.9, pair=min(m["carry"],m["held"])>=.9,
                  lift=m["hold_mm"]>=40. and m["raised"]>=.05, slip=m["slip_mm"]<=12.,
                  lower_bite=m["lower_N"]<.05, second=m["lower_lift_mm"]<8. and m["lower_drag_mm"]<10.,
                  release=m["tail_N"]<=.001 and m["end_gap_mm"]>=30. and m["retreat_mm"]>=40.,
                  settle=m["settle_m_s"]<=.05, strain=m["peak_strain"]<=.25,
                  penetration=m["indent_mm"]<=indent_mm and m["min_z_mm"]>=0.,
                  activation=m["airborne_min_mm"]>=5.)
    return sorted(k for k,v in checks.items() if not v)


def load_window(q, start, end):
    """Report the weaker of the top contacts and the stronger lower contact."""
    block = q[start-FIRST:end-FIRST,:,2,:2]
    both, other = block[:,:,0].min(axis=1), block[:,:,1].max(axis=1)
    return dict(exchanges=len(block), paired=int(np.sum(both>=.05)), minimum_N=float(both.min()),
                lower_peak_N=float(other.max()), samples=len(both[::20]),
                sample_paired=int(np.sum(both[::20]>=.05)))


def audit(name):
    from robot import laundry_room
    decoded = scene(name,"full")
    a, report, folder = decoded.a, decoded.record, decoded.folder
    prefix = json.loads((folder/"grip.json").read_bytes())
    tag = json.loads((folder/(report["run"]+".start.json")).read_bytes())
    required(tag["through"]=="full" and all(report[k]==v for k,v in tag.items()),"start")
    required(all(report[k]==prefix[k] for k in ("cell","journal","source","grip","probe","root_sha256")),
             "cross-stage linkage")
    p = report["progress"]
    required((p["begin"],p["end"],p["blocks"],report["clock"])==(FIRST,END,172,2052060)
             and p["fresh"]+p["restored"]==END-FIRST and p["observed"]==1710
             and report["performance"]["new_steps"]==60*p["fresh"]
             and report["performance"]["replayed_exchanges"]==p["restored"],"time coverage")
    q = np.empty((END-FIRST,2,3,3),dtype=np.float64)
    link, start = report["root_sha256"], FIRST
    observations, snapshots, last_task = [], [], None
    for j,end in enumerate([*range(37601,END,200),END]):
        filename = f"block-{j:04d}.npz" if end<END else "tail-"+report["run"]+".npz"
        path = folder/filename
        required(path.resolve()==path and path.parent==folder,"block locality")
        meta, r, link = read_block(path,link,start,end)
        q[start-FIRST:end-FIRST] = r["journal"]
        observations.extend(meta["observations"])
        start = end
        if end==END:
            required(report["tail"]==filename and meta["rigid_sha256"]==report["terminal_rigid_sha256"]
                     ==report["metrics"]["final_sha256"],"terminal state")
            break
        tick = end-1
        last_task = meta["task"]
        required(r["clock"].tolist()==[60*(end-FIRST)] and np.isfinite(r["x"]).all()
                 and np.isfinite(r["v"]).all(),"finite checkpoint")
        np.testing.assert_array_equal(r["w_x"],r["x"]+a.origin)
        np.testing.assert_array_equal(r["w_forces"].T,q[tick-FIRST,:,2,:2])
        if tick==LIFT:
            required(link==prefix["progress"]["chain_sha256"] and
                     digest(q[:end-FIRST].tobytes())==prefix["progress"]["reactions_sha256"] and
                     meta["rigid_sha256"]==prefix["terminal_rigid_sha256"],"unchanged Grip prefix")
        if tick>=LIFT and "w_before" in r:
            n = len(a.sheets[-1].vertices)
            rise = (r["w_x"]-r["w_before"])[-n:,2]
            snapshots.append((tick,float(rise.max()),float(a.sheets[-1].mass_fraction@(rise>=.025))))
    required(start==END and link==p["chain_sha256"] and digest(q.tobytes())==p["reactions_sha256"],"chain")
    required([row["tick"] for row in observations]==list(range(38200,LIFT,20)),"observer")
    for row in observations:
        check_observation(row,row["tick"],q[row["tick"]-FIRST])
    check_motion(observations,report["probe"])
    check_closure(q,last_task["acquisition"],report["grip"])
    m = report["metrics"]
    hold = round(float(a.p.path.t[a.p.names.index("Hold")])*4000)
    stop = hold+1400
    required(LIFT<hold<stop<END and hold%20==0,"hold window")
    duty = q[LIFT-FIRST:stop-FIRST:20,:,2,0].min(axis=1)
    np.testing.assert_array_equal(last_task["grasp_frames"],duty)
    h,raised,normal,other = np.asarray(last_task["dwell"]).T
    required(len(h)==70,"hold samples")
    np.testing.assert_array_equal(normal,duty[-70:])
    np.testing.assert_array_equal(other,q[hold-FIRST:stop-FIRST:20,:,2,1].max(axis=1))
    checked = 0
    for tick,high,fraction in snapshots:
        if hold<=tick<stop:
            idx = (tick-hold)//20
            equal(high,h[idx],"saved vertex height")
            equal(fraction,raised[idx],"saved raised mass")
            checked += 1
    required(checked==7,"hold mesh clock")
    for k,v in dict(bite=report["grip"]["bite"], carry=np.mean(duty>=.05), held=np.mean(normal>=.05),
                    hold_mm=h.min()*1000., raised=raised.min(), lower_N=other.max(),
                    slip_mm=last_task["slip"]*1000., peak_contact_N=q[1::20,:,2,0].max(),
                    lower_peak_N=q[1::20,:,2,1].max(), lower_lift_mm=report["lower_lift_mm"],
                    lower_drag_mm=report["lower_drag_mm"]).items():
        equal(m[k],v,k)
    limit = 500.*min(piece.thickness for piece in laundry_room.pieces(a.z["room"]))
    faults = test_limits(m,limit)
    events = set(report["events"])
    required(set(faults)<=events and (not events)==(report["outcome"]=="pass"),"gate consistency")
    _, original, identity = journal(ROOT/".local/progress",a.row)
    archived = original["journal"]
    exact = q[:len(archived)].tobytes()==archived.tobytes()
    required(report["journal"]==identity and report["archive"]["ticks"]==len(archived)==33482
             and report["archive"]["exact"]==exact,"historical reference")
    if name.startswith("nodes"):
        old = a.row
        required(exact and report["archive_control_ok"] and report["reference_match"]
                 and all(report[k]==old[k] for k in ("events","event_s","outcome"))
                 and all(m[k]==old["metrics"][k] for k in ("initial_sha256","final_sha256","interference")),
                 "original control")
    return serial(dict(batch="cxcloth09",cell=name,stage="full",outcome=report["outcome"],
                       reader_sha256=digest((HERE/"carry.py").read_bytes()),
                       full_sha256=decoded.report_sha256,grip_sha256=digest((folder/"grip.json").read_bytes()),
                       chain_sha256=link,blocks=p["blocks"],exchanges=len(q),archived_overlap=len(archived),
                       archive_exact=exact,tail_beyond_reference=len(q)-len(archived),
                       first_hold=hold,hold_mesh_checks=checked,hold_samples=len(h),events=report["events"],
                       scalar_faults=faults,indent_limit_mm=limit,margin_mm=p["margin_mm"],
                       carry=load_window(q,LIFT,stop), hold=load_window(q,hold,stop),
                       tail_peak_N=float(q[-1400:,:,2,:2].max()),
                       all_lower_peak_N=float(q[:,:,2,1].max())))


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("cell",choices=CELLS)
    args = cli.parse_args()
    if os.environ.get("CUDA_VISIBLE_DEVICES")!="" or len(os.sched_getaffinity(0))!=1:
        raise RuntimeError("Use single-lane CPU reader")
    print(json.dumps(audit(args.cell),sort_keys=True,allow_nan=False,indent=2))
