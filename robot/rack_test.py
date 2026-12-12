"""Free-motion comparison for the opposed rack. No joint stops or gravity."""
import mujoco as mj
import numpy as np
from .ledger import digest
from .rack import actuator,voltage,TARGET,CAP,DAMPING


def model(dt,transmission):
    if transmission not in ("pair","tendon"):
        raise ValueError("Unknown transmission")
    drive="".join(actuator(a,shared=transmission=="tendon") for a in "lr")
    bodies="".join(f'<body><joint name="{a}" type="slide" damping="18" frictionloss=".28"/>'
                   '<geom type="sphere" size=".01" mass=".149" conaffinity="0" contype="0"/></body>'
                   for a in "lr")
    return f"""<mujoco><option integrator="implicitfast" gravity="0 0 0" timestep="{dt}"/>
    <worldbody>{bodies}</worldbody>
    <tendon><fixed name="mean"><joint joint="l" coef=".5"/><joint joint="r" coef=".5"/></fixed></tendon>
    <actuator>{drive}</actuator></mujoco>"""


def solve(c,row,capture=None):
    dt=c["dt"]
    request=c["request"]
    xml=model(dt,c["transmission"])
    m=mj.MjModel.from_xml_string(xml)
    v=mj.MjData(m)
    n=round(1./dt)
    vel=np.empty(n)
    for i in range(n):
        v.ctrl[:]=voltage(request,.5*(v.qvel[0]+v.qvel[1]))
        mj.mj_step(m,v)
        vel[i]=.5*(v.qvel[0]+v.qvel[1])
    peak=np.max(abs(vel))
    steady=vel[-n//10:].mean()
    expected=min((CAP-.28)/(DAMPING+18.),(request-.28)/18.)
    events=[]
    if not np.isfinite(vel).all() or abs(v.time-1.)>.5*dt:
        events.append("solver")
    if peak>TARGET:
        events.append("jaw_speed")
    if abs(steady-expected)>=.001:
        events.append("steady")
    row.update(assets_sha256=digest(xml.encode()),outcome="fail" if events else "pass",
               cause="simulation" if events else "none",events=events,
               metrics=dict(speed_mm_s=1000*peak,peak_ms=1000*dt*(int(np.argmax(abs(vel)))+1),
                            steady_mm_s=1000*steady,expected_mm_s=1000*expected,
                            first_mm_s=1000*vel[0],position_mm=1000*v.qpos[0]))
