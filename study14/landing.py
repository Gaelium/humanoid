"""How much each way of reading a contact force depends on the settings of the simulation: a plate of .38 kg lands on a worktop with nobody holding it, and is measured with softer and harder contacts and
with smaller steps. Calculation, no robot.

    python -m study14.landing

The robot's models have a contact time (solref) of 5 ms and steps of .25 ms.
"""
import mujoco as mj
import numpy as np

SPANS = None, .001, .005, .010          # s; None: one step
LANDINGS = (.05, 0.), (.05, 1.), (.10, 1.), (.10, 4.)          # m/s, degrees
SETTINGS = (.0025, .00025), (.005, .00025), (.005, .000125), (.005, .0000625), (.010, .00025), (.020, .00025)       # s: contact time, step


def model(contact, step):
    ring = "".join(f'<geom type="sphere" size=".002" pos="{.1 * np.cos(a)} {.1 * np.sin(a)} .02" mass="{.38 / 16}" contype="0" conaffinity="0"/>' for a in np.linspace(0, 2 * np.pi, 16, endpoint=False))
    return mj.MjModel.from_xml_string(f'<mujoco><option timestep="{step}" integrator="implicitfast" cone="elliptic" impratio="8"><flag multiccd="enable"/></option><default><geom solref="{contact} 1" solimp=".94 .99 .001" '
                                      f'friction=".65 .003 .0005"/></default><worldbody><geom name="s" type="box" size=".3 .65 .02" pos="0 0 -.02"/><body name="a"><freejoint/>'
                                      f'<geom name="f" type="cylinder" size=".0869 .002" pos="0 0 .002" mass=".001"/>{ring}</body></worldbody></mujoco>')


def land(m, speed, tilt, seconds=.12):
    """Highest upward force beyond the weight, as the mean over each of SPANS."""
    v, w, step = mj.MjData(m), np.zeros(6), m.opt.timestep
    mj.mju_axisAngle2Quat(v.qpos[3:], np.array([np.cos(.3), np.sin(.3), 0.]), np.radians(tilt))
    v.qpos[2], v.qvel[2], out = .0869 * np.sin(np.radians(tilt)) + 1e-5, -speed, []
    for _ in range(round(seconds / step)):
        mj.mj_step(m, v)
        up = 0.
        for j in range(v.ncon):
            mj.mj_contactForce(m, v, j, w)
            up += (1. if v.contact.geom[j][0] == 0 else -1.) * v.contact.frame[j][2] * w[0]
        out.append(max(0., up + m.opt.gravity[2] * m.body_subtreemass[1]))
    total = np.concatenate(([0.], np.cumsum(out)))
    return [float(max(total[n:] - total[:-n]) / n) for n in (round(s / step) if s else 1 for s in SPANS)]


if __name__ == "__main__":
    print("N beyond the weight of 3.7 N: highest at one step, mean over 1, 5 and 10 ms")
    for speed, tilt in LANDINGS:
        print(f"lands with {speed} m/s, tilted by {tilt:g} degrees")
        for contact, step in SETTINGS:
            print(f"  contact time {1e3 * contact:4.1f} ms, step {1e3 * step:.4f} ms: " + " ".join(f"{x:6.1f}" for x in land(model(contact, step), speed, tilt)))
