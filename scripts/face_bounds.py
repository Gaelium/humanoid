"""Verify the saved first triangle per tip on independent local coordinates."""
import numpy as np
from robot.section_depth import depth_range
from robot.shoulder_depth import shoulder_range
from robot.fingers import tips
from robot.pad_shape import STRIP,STEP


def bounds(r):
    c,m=r["initial"],r["metrics"]
    rows=[]
    traces=m.get("crossings",[])
    if "solver" in r["events"]:
        assert not traces
        return rows
    assert len(traces) in (2,4)
    for i,a in enumerate(traces):
        assert i==a["tip"]
        tip=tips(c)[i%2]
        assert a["kind"]==tip.body
        assert a.get("pressure_ms") is None or m["jaw_indent_mm"]>=1000.*c["radius"]+.5-.000001
        if a["faces"]:
            assert abs(a["cross_ms"]-1000*c["dt"]*a["step"])<.000001
            half=np.asarray(tip.half)*1000.
            np.testing.assert_allclose(a["half_mm"],half,rtol=0.,atol=1.e-6)
            if tip.body=="stepped":
                check=shoulder_range(a["triangle_mm"],half,500.*getattr(tip,"strip_span",STRIP),
                                     1000.*getattr(tip,"cutback",STEP),c["order"])
            else:
                check=depth_range(a["triangle_mm"],half,tip.body,c["order"])
            # Coordinates and reported bounds were independently rounded to 1e-6 mm.
            assert a["upper_mm"]-a["lower_mm"]<=.0000111
            assert a["lower_mm"]-check["upper_mm"]<.000002
            assert check["lower_mm"]-a["upper_mm"]<.000002
            assert abs(check["sampled_mm"]-a["sampled_mm"])<.000002
            assert a["sampled_mm"]<=a["upper_mm"]+.000001
            assert abs(sum(a["barycentric"])-1.)<=.000002
            np.testing.assert_allclose(np.asarray(a["barycentric"])@np.asarray(a["triangle_mm"]),
                                       a["local_mm"],rtol=0.,atol=.0001)
            label=("inside" if a["lower_mm"]>.5000015 else
                   "clear" if a["upper_mm"]<.4999985 else "borderline")
        else:
            label="none"
        rows.append(dict(id=r["id"],case=r["case"],tip=i,kind=tip.body,
                         order=c["order"],faces=a["faces"],legacy_faces=a.get("legacy_faces"),
                         face=a.get("face"),cross_ms=a.get("cross_ms"),legacy_ms=a.get("legacy_ms"),
                         pressure_ms=a.get("pressure_ms"),lower_mm=a.get("lower_mm"),
                         upper_mm=a.get("upper_mm"),sampled_mm=a.get("sampled_mm"),decision=label,
                         **{k+"_mm":v for k,v in zip("xyz",a.get("local_mm",[None]*3))}))
    observed=any(a["faces"] or a["pressure_ms"] is not None for a in rows)
    assert observed==("face_into_hand" in r["events"])
    return rows


def material(r):
    c,m=r["initial"],r["metrics"]
    checks=bounds(r)
    ingress=[q for q in checks if q["faces"]]
    first=min(ingress,key=lambda q:q["cross_ms"]) if ingress else {}
    return dict(faces=sum(x["faces"] for x in checks) if checks else None,
                first_ms=first.get("cross_ms"),lower_mm=first.get("lower_mm"),
                upper_mm=first.get("upper_mm"),sampled_mm=first.get("sampled_mm"),
                pressure_ms=min((q["pressure_ms"] for q in checks if q["pressure_ms"] is not None),default=None),
                pressure_kPa=m.get("pressure_kPa"),jaw_indent_mm=m.get("jaw_indent_mm"),
                speed_m_s=m.get("speed_m_s"),travel_mm=m.get("travel_mm"),
                peak_jaw_N=m.get("peak_jaw_N"),peak_down_N=m.get("peak_down_N"),
                lift_N=m.get("lift_drive_N"),strain=m.get("strain"),
                pair_mm_s=max(m.get("peak_pair_mm_s",[]),default=None),
                complete="clock" not in r["events"] and "solver" not in r["events"],
                stop_s=m.get("stop_s"))


def spread(r):
    c,m=r["initial"],r["metrics"]
    return dict(id=r["id"],case=r["case"],drop=c["drop_case"],gripper=c["gripper"],
                order=c["order"],khz=round(.001/c["dt"]),refit=c["refit"],
                mesh_mm=1000*c["size"][0]/(c["mesh"][0]-1),
                passed=r["outcome"]=="pass",events=" ".join(r["events"]),
                state=m.get("state_sha256"),samples=m.get("trace_samples"),
                input_flags=" ".join(m["start_flags"]) if "start_flags" in m else None,
                start_speed=m.get("drop",{}).get("end_speed95_m_s"),
                drift_mm=max(m.get("tracking_mm",[]),default=None),
                carry_mm=max(m.get("carry_motion_mm",[]),default=None),
                lift_mm=min(m.get("hold_min_mm",[]),default=None),
                held=min(m.get("hold_fraction",[]),default=None),
                retention=min(m.get("carry_fraction",[]),default=None),
                coverage=m.get("projection"),span_mm=m.get("hem_span_mm"),
                force_N=m.get("end_force_N"),retreat_mm=m.get("retreat_mm"),
                **material(r))
