"""Where the turned normals come from: a round foot of a dish on a flat box, in poses drawn at random, looked at by MuJoCo's collision detectors. Calculation, no robot. Every pose touches: its lowest
point is up to .6 mm deep in the box, its tilt up to 2 degrees.

    python -m study14.normals [POSES]

"native" is the detector of MuJoCo since 3.3 (nativeccd), "libccd" the one before it. Every model of this project runs with native and multiccd, which asks four more times with the shape turned a little.
"""
import sys

import mujoco as mj
import numpy as np

SUPPORT = dict(worktop='type="box" size=".3 .65 .02" pos="0 0 -.02"', basin='type="box" size=".171 .173 .0005" pos="0 0 -.0005"', wire='type="capsule" size=".004" fromto="-.155 0 -.004 .155 0 -.004"',
               canister='type="cylinder" size=".029 .062" pos="0 0 -.062"')
ARTICLE = dict(plate='type="cylinder" size=".1035 .002" pos="0 0 .002"', bowl='type="cylinder" size=".055 .002" pos="0 0 .002"', jar='type="cylinder" size=".04 .07" pos="0 0 .07"',
               bin='type="box" size=".12 .09 .004" pos="0 0 .004"', wall='type="box" size=".004 .03 .03" pos="0 0 .03"')
PAIRS = ("worktop", "plate"), ("worktop", "bowl"), ("worktop", "jar"), ("worktop", "bin"), ("worktop", "wall"), ("basin", "plate"), ("wire", "plate"), ("canister", "plate"), ("canister", "jar")
HALF = dict(worktop=(.15, .4), basin=(.02, .02), wire=(.01, .01), canister=(.01, .01))         # m: how far the article stands from the middle of its support


def model(support, article, native, multi):
    return mj.MjModel.from_xml_string(f'<mujoco><option timestep=".00025" cone="elliptic" impratio="8"><flag multiccd="{multi}" nativeccd="{native}"/></option><worldbody><geom name="s" {SUPPORT[support]}/>'
                                      f'<body name="a"><freejoint/><geom name="f" {ARTICLE[article]} mass=".4"/></body></worldbody></mujoco>')


def lowest(m, v, g):
    """Height of the lowest point of a box or a cylinder."""
    up, size = v.geom_xmat[g].reshape(3, 3)[2], m.geom_size[g]
    return v.geom_xpos[g][2] - (size[0] * np.hypot(up[0], up[1]) + size[1] * abs(up[2]) if m.geom_type[g] == mj.mjtGeom.mjGEOM_CYLINDER else float(np.abs(up) @ size))


def count(support, article, native, multi, poses, seed=14):
    """-> (poses that touch, those with a turned normal, contacts, turned contacts)"""
    m, rng = model(support, article, native, multi), np.random.default_rng(seed)
    v, s, f = mj.MjData(m), m.geom("s").id, m.geom("f").id
    out = np.zeros(4, int)
    a, b, q = np.zeros(4), np.zeros(4), np.zeros(4)
    for _ in range(poses):
        way, tilt, turn, depth = rng.uniform(0., 2 * np.pi), np.radians(rng.uniform(0., 2.)), rng.uniform(0., 2 * np.pi), 1e-3 * rng.uniform(0., .6) * rng.uniform()
        mj.mju_axisAngle2Quat(a, np.array([np.cos(way), np.sin(way), 0.]), tilt)
        mj.mju_axisAngle2Quat(b, np.array([0., 0., 1.]), turn)
        mj.mju_mulQuat(q, a, b)
        v.qpos[:] = *(rng.uniform(-h, h) for h in HALF[support]), 0., *q
        mj.mj_kinematics(m, v)
        v.qpos[2] -= lowest(m, v, f) + depth
        mj.mj_kinematics(m, v)
        mj.mj_collision(m, v)
        apart = v.geom_xpos[f] - v.geom_xpos[s]
        down = sum((1. if v.contact.geom[j][0] == s else -1.) * float(v.contact.frame[j][:3] @ apart) < 0. for j in range(v.ncon))
        out += v.ncon > 0, down > 0, v.ncon, down
    return out


if __name__ == "__main__":
    n = int(sys.argv[1]) if len(sys.argv) > 1 else 20000
    print(f"MuJoCo {mj.__version__}, {n} poses for each line")
    for pair in PAIRS:
        for native, multi in (("enable", "enable"), ("enable", "disable"), ("disable", "enable")):
            poses, bad, contacts, down = count(*pair, native, multi, n)
            print(f"{pair[1]} on {pair[0]}, {'native' if native == 'enable' else 'libccd'}{', multiccd' * (multi == 'enable')}: a turned normal in {bad} of {poses} poses, {down} of {contacts} contacts")
