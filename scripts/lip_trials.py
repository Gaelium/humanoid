"""G5e. Check open, empty contact volume before stepping the complete deployment."""
import mujoco as mj
import numpy as np

from scripts.rim_trials import aligned
from scripts.challenges import store
from robot import home_motion as motion,home_transfer,home_room


def lip(nominal):
    s=aligned(nominal)
    s["common"].update(align=True,along=True,shallow=True,load_audit=True)
    s["grid"].update(task=["bowl","plate"])
    if nominal:
        s["grid"].update(short_end=["","ab","a"])
    return s


def witness(c):
    z,p,record=home_transfer.commands(c)
    if not record["executed"]:
        raise ValueError("Undefined grip")
    b,m,v,_,_=home_room.build(z,p)
    frame=p.path.values[p.names.index("Grip")]
    v.joint("chassis").qpos[0]=frame[0]
    q,_=motion.project(frame[1:].reshape(1,2,6),p.d)
    v.qpos[m.jnt_qposadr[[m.joint(k).id for k in b.names]]]=q.ravel()
    for tag,h in zip("ab",q[0]):
        v.joint(tag+"weight").qpos[0]=1.44-h[0]
        for key in "lr":
            v.joint(tag+key).qpos[0]=.5*p.gap
    mj.mj_fwdPosition(m,v)
    contacts={}
    for (i,j),dist in zip(v.contact.geom,v.contact.dist):
        if m.geom("floor").id in (i,j):
            continue
        pair=" ".join((m.geom(i).name,m.geom(j).name))
        contacts[pair]=max(contacts.get(pair,0.),round(float(-dist*1000.),6))
    return contacts


if __name__=="__main__":
    store("lipstart",lip(True))
    store("liprooms",lip(False))
