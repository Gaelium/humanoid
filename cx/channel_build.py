"""Compile matched C, J, K stowed robot models and audit the changed composite inertia."""
from xml.etree import ElementTree as ET
import json

import numpy as np

from . import channel, forward, frozen
from .reference import ROOT, FABLE, sha


def tensor(m, i):
    import mujoco as mj
    r = np.empty(9)
    mj.mju_quat2Mat(r,m.body_iquat[i])
    r = r.reshape(3,3)
    return r@np.diag(m.body_inertia[i])@r.T


def center_inertia(half, mass):
    a = np.asarray(half)*.001
    return mass/3. * (np.dot(a,a)*np.eye(3)-np.diag(a*a))


def offset_inertia(point, mass):
    p = np.asarray(point)
    return mass*(np.dot(p,p)*np.eye(3)-np.outer(p,p))


def verify_shift(base, changed, name, side, masses):
    """Independent box and parallel-axis calculation about the forearm frame origin."""
    i = base.body(side+"fore").id
    mass = base.body_mass[i]
    before = base.body_ipos[i]
    moment = mass*before.copy()
    inertia = tensor(base,i)+offset_inertia(before,mass)
    for label,sign in (("C",-1.),(name,1.)):
        for key, box in channel.envelopes(label).items():
            w = sign*masses[key]
            p = np.array(box.center)*.001
            moment += w*p
            inertia += center_inertia(box.half,w)+offset_inertia(p,w)
    center = moment/mass
    expected = inertia-offset_inertia(center,mass)
    error = float(np.max(abs(expected-tensor(changed,i))))
    if (not np.allclose(changed.body_ipos[i],center,rtol=0.,atol=1.e-10)
            or error>1.e-8 or abs(mass-.70)>1.e-10):
        raise ValueError("Compiled centroid or inertia disagrees with analytical transport")
    return dict(kg=mass,centroid_mm=(center*1000).tolist(),shift_mm=((center-before)*1000).tolist(),
                principal_kg_m2=changed.body_inertia[i].tolist(),tensor_error_kg_m2=error)


def validate_layout(doc, model, name):
    expected = dict(yawcase=.16,fore=.37,beltcase=.03)
    for side in "ab":
        bid = model.body(side+"fore").id
        for key, box in channel.envelopes(name).items():
            geom, = doc.findall(f".//geom[@name='{side}{key}']")
            box.require(geom)
            j = model.geom(side+key).id
            if (float(geom.get("mass"))!=expected[key] or model.geom_bodyid[j]!=bid
                    or not np.allclose(model.geom_pos[j]*1000.,box.center,rtol=0.,atol=1.e-8)
                    or not np.allclose(model.geom_size[j]*1000.,box.half,rtol=0.,atol=1.e-8)
                    or not np.array_equal(model.geom_quat[j],[1.,0.,0.,0.])):
                raise ValueError("Different box frame or proxy mass")
    return expected


def run():
    source = frozen.activate()
    from fable import g7, hardware, world
    from robot import home_domain,home
    import mujoco as mj
    if mj.__version__!="3.3.7":
        raise RuntimeError("Use the native G7 environment")
    case = dict(g7.requests()[2],mode="E")
    room = home_domain.conditions(case)
    records = {}
    with forward.installed(),channel.installed():
        for tag,variant in (("C","flatmixed"),("J",forward.NAME),("K",channel.NAME)):
            c = world.settings(dict(case,variant=variant),room)
            _,m,v,xml,_ = hardware.build(c,world.stub_plan())
            masses = validate_layout(ET.fromstring(xml),m,tag)
            reset = home.state_hash(v)
            if tag=="C":
                base, reference = m,reset
            fields = ("body_mass","body_parentid","body_pos","body_quat","jnt_pos","jnt_axis",
                      "jnt_range","actuator_ctrlrange","actuator_forcerange","geom_bodyid","geom_quat")
            if (reset!=reference or m.ngeom!=base.ngeom or m.nbody!=base.nbody
                    or any(not np.array_equal(getattr(base,k),getattr(m,k)) for k in fields)):
                raise ValueError("Changed start, plant topology or actuation")
            edits = []
            for j in range(m.ngeom):
                geom = m.geom(j).name
                if geom!=base.geom(j).name:
                    raise ValueError("Changed geometry order")
                if any(not np.array_equal(getattr(base,k)[j],getattr(m,k)[j])
                       for k in ("geom_pos","geom_type","geom_size")):
                    edits.append(geom)
            delta = {"C":(), "J":("yawcase",), "K":("yawcase","fore")}[tag]
            if sorted(edits)!=sorted(s+k for s in "ab" for k in delta):
                raise ValueError("Unexpected geometry edits")
            for i in range(base.nbody):
                if m.body(i).name in ("afore","bfore"):
                    continue
                for k in ("body_ipos","body_iquat","body_inertia"):
                    if not np.array_equal(getattr(base,k)[i],getattr(m,k)[i]):
                        raise ValueError("Unrelated inertia changed")
            records[tag] = dict(xml=sha(xml.encode()),changed=edits,
                                bodies={s:verify_shift(base,m,tag,s,masses) for s in "ab"})
    return dict(batch="cxcase03",stage="model",fable=FABLE,fable_subset=source,seed=case["seed"],
                reset=reference,mujoco=mj.__version__,models=records,assigned_kg=masses,
                fit={tag:channel.fit(tag) for tag in ("J","K")},stock=channel.stock(),
                files={k:sha((ROOT/"cx"/k).read_bytes()) for k in ("channel.py","channel_build.py","forward.py")})


if __name__=="__main__":
    print(json.dumps(run(),indent=2,sort_keys=True,allow_nan=False))
