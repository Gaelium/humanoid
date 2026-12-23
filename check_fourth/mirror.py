"""Fourth check: is firstbuild-high the mirror image of firstbuild, in the plant that is really built, and nothing else?

    python -m check_fourth.mirror [INDEX ...]      builds plants only, no simulation

For each request the plant of none, X and X-high is built by score.run.Built, as for a scored run. Every array of the MuJoCo model, the state at
the start, the servo, the sensors and the noise generator are compared, not a list of names chosen beforehand.
"""
import sys

import mujoco as mj
import numpy as np

from score import conditions, controllers, run, sets


def arrays(x):
    out = {}
    for k in dir(x):
        if k.startswith("_"):
            continue
        try:
            v = getattr(x, k)
        except Exception:
            continue
        if isinstance(v, np.ndarray):
            out[k] = v.copy()
        elif isinstance(v, (int, float)):
            out[k] = np.array(v)
    return out


def plant(plan, request, name):
    room = request["room"]
    hidden = lambda stream: conditions.hidden(sets.salt("dev150"), request, stream)
    e = conditions.Errors(conditions.CONDITIONS[name], hidden("errors"))
    z = run.Built(plan, room, e, hidden, {})
    r = z.robot
    s = r.servo
    names = [r.m.geom(i).name for i in range(r.m.ngeom)]
    return dict(m=arrays(r.m), v=arrays(r.v), names=names, body=[r.m.body(i).name for i in range(r.m.nbody)], zero=s.sensor.zero.copy(), play=np.array(s.play).copy(), noise=repr(r.noise.bit_generator.state),
                servo={k: np.array(v, dtype=float) for k, v in vars(s).items() if isinstance(v, np.ndarray) and v.dtype.kind in "fi"}, world=z.world, e=e, first=r._read(), goal=r.task.goal.copy() if getattr(r.task, "goal", None) is not None else None,
                allowed=(r.task.allowed, r.task.support, r.task.object, r.task.handle), xml=r.assets, reach=s.reach)


def moved(a, b, eps=0.):
    """{name of the array: largest difference} of everything that is not equal bit for bit."""
    out = {}
    for k in a:
        if a[k].shape != b[k].shape:
            out[k] = "shape"
        elif not np.array_equal(a[k], b[k], equal_nan=a[k].dtype.kind == "f"):
            out[k] = float(np.nanmax(np.abs(a[k].astype(float) - b[k].astype(float))))
    return out


# arrays that follow from the places of the scene, by MuJoCo's compiler
FOLLOW = {"bvh_aabb", "geom_aabb", "geom_rbound", "dof_M0", "light_poscom0", "cam_poscom0", "bvh_nodeid", "light_pos0", "body_invweight0", "dof_invweight0", "qpos0", "qpos_spring", "stat", "body_pos", "geom_pos", "geom_size"}


def main(indices):
    total, bad = 0, 0
    for i in indices:
        q = sets.request("dev150", i)
        plan = controllers.known(controllers.brief(q, {}), controllers.anonymous(q["room"]))
        if plan.prog is None:
            print(i, q["task"], "refused")
            continue
        base = plant(plan, q, "none")
        for name in ("mid", "firstbuild"):
            low, high = plant(plan, q, name), plant(plan, q, name + "-high")
            mm, wrong = conditions.CONDITIONS[name].low_mm, []
            m0, ml, mh = base["m"], low["m"], high["m"]
            root = m0["body_rootid"][m0["geom_bodyid"]]
            robot = root == low["body"].index("base")
            dl, dh = 1e3 * (low["v"]["geom_xpos"] - base["v"]["geom_xpos"]), 1e3 * (high["v"]["geom_xpos"] - base["v"]["geom_xpos"])
            # robot parts: the same in both plants. Their places differ from "none" by the joint zeros only
            if not np.array_equal(low["v"]["geom_xpos"][robot], high["v"]["geom_xpos"][robot]) or not np.array_equal(low["v"]["geom_xmat"][robot], high["v"]["geom_xmat"][robot]):
                wrong.append("robot moved")
            sideways = np.abs(dl[~robot, :2] - dh[~robot, :2]).max()
            mirror = np.abs(dl[~robot, 2] + dh[~robot, 2]).max()
            heights = sorted({(round(float(a), 4) + 0., round(float(b), 4) + 0.) for a, b in dl[~robot][:, [2]].tolist() and zip(dl[~robot, 2], dh[~robot, 2])})
            stays = [n for n, r, l in zip(low["names"], robot, dl) if not r and np.abs(l).max() < 1e-6]
            other = [n for n, r, l in zip(low["names"], robot, dl) if not r and np.abs(l).max() >= 1e-6 and abs(abs(l[2]) - mm) > 1e-6]
            size = 1e3 * (ml["geom_size"] - m0["geom_size"]), 1e3 * (mh["geom_size"] - m0["geom_size"])
            if sideways > 1e-9 or mirror > 1e-9:
                wrong.append(f"not a mirror image: sideways {sideways}, height {mirror}")
            # a part that stretches sideways does so by the same amount in both; one that stretches in height by the opposite amount
            uneven = np.minimum(np.abs(size[0] + size[1]), np.abs(size[0] - size[1])).max()            # mm
            tall = sorted({low["names"][j] for j in np.flatnonzero((np.abs(size[0] - size[1]) > 1e-6).any(axis=1))})
            if set(tall) - set(other):
                wrong.append(f"other sizes {tall}")
            if uneven > 1e-3:
                wrong.append(f"sizes {uneven}")
            differ = moved(ml, mh)
            if set(differ) - FOLLOW:
                wrong.append({k: differ[k] for k in set(differ) - FOLLOW})
            for k in ("dof_M0", "body_invweight0", "dof_invweight0"):
                if k in differ and differ[k] > 1e-9:
                    wrong.append((k, differ[k]))
            # body places, start state: only the article (or furniture) moves
            b = [low["body"][j] for j in np.flatnonzero((ml["body_pos"] != mh["body_pos"]).any(axis=1))]
            free = np.flatnonzero(low["v"]["qpos"] != high["v"]["qpos"])
            joint = sorted({int(np.flatnonzero(m0["jnt_qposadr"] <= j)[-1]) for j in free})
            for k in ("qvel", "ctrl", "act"):
                if not np.array_equal(low["v"][k], high["v"][k]):
                    wrong.append(k)
            if moved(low["servo"], high["servo"]) or any(not np.array_equal(low[k], high[k]) for k in ("zero", "play")) or any(low[k] != high[k] for k in ("noise", "reach", "allowed")):
                wrong.append("servo, zeros, play, noise or rules")
            a, c = low["first"], high["first"]
            if not all(np.array_equal(getattr(a, f)[k], getattr(c, f)[k], equal_nan=True) for f in ("q", "load", "jaw", "jaw_load", "wrist_N") for k in "ab") or a.base != c.base:
                wrong.append("first reading")
            total, bad = total + 1, bad + bool(wrong)
            print(f"{i} {q['task']} {'familiar' if q['familiar'] else 'unfamiliar'} {name}: heights low/high {heights} mm; stays {stays}; half as far {other}, sizes uneven by {uneven:.1e} mm; bodies whose place differs {b}, {len(free)} start coordinates of joints "
                  f"{[int(m0['jnt_type'][j]) for j in joint]}; zeros up to {1e3 * np.abs(low['zero']).max():.2f} mrad; {'WRONG ' + str(wrong) if wrong else 'mirror image, nothing else'}", flush=True)
    a, c = conditions.CONDITIONS, conditions.MAIN
    print(f"{total - bad} of {total} pairs of plants are mirror images and nothing else; MAIN {c}; in CONDITIONS {sorted(a)}")
    for n in ("mid", "firstbuild"):
        x, y = a[n].record(), a[n + "-high"].record()
        print("  ", n, {k: (x[k], y[k]) for k in x if x[k] != y[k]}, "of", len(x), "fields")


if __name__ == "__main__":
    main([int(x) for x in sys.argv[1:]] or [0, 16, 31, 47, 63, 79, 95, 111, 127, 140])
