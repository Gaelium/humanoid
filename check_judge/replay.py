"""Repeats one run of base02 and writes its raw motion to a file, for check_judge/judge.py. simq entry: check_judge.replay:job.

Parameters: index, controller, condition, out (a folder outside the repository), final (the final state hash of the record),
model (true: keep the model too, to draw it). The folders score/, rig/, control/, robot/, fable/ and bodies/ of this branch are
those of a042613 (git diff a042613 -- score rig control robot fable bodies native simq is empty).

Recorder hangs on the simulated robot beside the scorer's own observer. It reads and never writes. Its ``near`` makes the robot
advance one physics step (0.25 ms) at a time, so that contacts are seen at every physics step and not only every 5 ms.
"""
import json
from pathlib import Path

import numpy as np

STATIC, ROBOT, ARTICLE = 0, 1, 2


class Recorder:
    def __init__(self):
        self.robot, self.step = None, 0
        self.t, self.phase, self.closed, self.pose, self.item, self.tcp, self.base, self.open, self.speed = ([] for _ in range(9))
        self.ticks, self.steps = [], []        # contact rows: [step, geom, geom, normal force N, distance m, x, y, z]

    def begin(self, robot):
        self.robot, m, v = robot, robot.m, robot.v
        root, base, item = m.body_rootid[m.geom_bodyid], m.body("base").id, m.body("article").id
        self.owner = np.where(root == base, ROBOT, np.where(root == item, ARTICLE, STATIC))
        self.names = [m.geom(i).name for i in range(m.ngeom)]
        self.wheel = np.isin(self.names, ("caster", "lefttire", "righttire"))
        self.floor = np.array(self.names) == "floor"
        self.tip = np.array([n[:1] in ("a", "b") and n[1:2] in ("l", "r") and n[2:] in ("pad", "strip", "nose") for n in self.names])
        self.surface = np.isin(self.names, ("surface", "draining_board", "basin"))
        self.pyramid = m.opt.cone == 0
        self.count, self.dt = robot.count, robot.dt

    def contacts(self, all_of_them):
        m, v = self.robot.m, self.robot.v
        n = v.ncon
        if not n:
            return
        g, at, dim = v.contact.geom[:n], v.contact.efc_address[:n], v.contact.dim[:n]
        a, b = self.owner[g[:, 0]], self.owner[g[:, 1]]
        roll = (self.wheel[g[:, 0]] & self.floor[g[:, 1]]) | (self.wheel[g[:, 1]] & self.floor[g[:, 0]])
        rob, art = (a == ROBOT) | (b == ROBOT), (a == ARTICLE) | (b == ARTICLE)
        grip = (self.tip[g[:, 0]] & (b == ARTICLE)) | (self.tip[g[:, 1]] & (a == ARTICLE))      # fingers on the article: every 5 ms is enough
        keep = np.ones(n, bool) if all_of_them else (rob & ~roll & ~grip) | (art & ~rob & ~(self.surface[g[:, 0]] | self.surface[g[:, 1]]))
        idx = np.flatnonzero(keep)
        if not len(idx):
            return
        force = np.zeros(len(idx))
        for j, k in enumerate(idx):
            if at[k] >= 0:
                force[j] = v.efc_force[at[k]:at[k] + 2 * (dim[k] - 1)].sum() if self.pyramid and dim[k] > 1 else v.efc_force[at[k]]
        rows = np.column_stack([np.full(len(idx), self.step), g[idx], force, v.contact.dist[idx], v.contact.pos[idx]])
        (self.ticks if all_of_them else self.steps).append(rows)

    def __call__(self, robot, t, phase, closed, pairs):
        if self.robot is None:
            self.begin(robot)
        self.step = round(t / robot.dt)
        v = robot.v
        self.t.append(t)
        self.phase.append(phase)
        self.closed.append(closed)
        self.pose.append(v.qpos.copy())
        x = v.body("article")
        self.item.append(np.r_[x.xpos, x.xmat.ravel()])
        j = v.joint("opening" if robot.task.furniture else "object")
        self.speed.append(np.r_[j.qvel, np.zeros(6 - len(j.qvel))])
        self.open.append(float(j.qpos[0]) if robot.task.furniture else 0.)
        self.tcp.append(np.r_[v.site("atcp").xpos, v.site("btcp").xpos])
        b = v.body("base")
        self.base.append(np.r_[b.xpos, b.xmat.ravel()])
        self.contacts(True)
        self.contacts(False)

    def near(self, robot):
        return True

    def between(self, robot, t):
        self.step = round(t / robot.dt)
        self.contacts(False)

    def save(self, path, **more):
        m, v, r = self.robot.m, self.robot.v, self.robot
        item = m.body("article").id
        words = sorted(set(self.phase))
        cat = lambda z: np.concatenate(z).astype(np.float32) if z else np.zeros((0, 8), np.float32)
        still = np.flatnonzero(self.owner == STATIC)
        np.savez_compressed(path, t=np.array(self.t), phase=np.array([words.index(p) for p in self.phase], np.int16), words=np.array(words),
                            closed=np.array(self.closed), q=np.array(self.pose), item=np.array(self.item), speed=np.array(self.speed), opening=np.array(self.open),
                            tcp=np.array(self.tcp), base=np.array(self.base), ticks=cat(self.ticks), steps=cat(self.steps), names=np.array(self.names), owner=self.owner,
                            body=np.array([m.body(int(b)).name for b in m.geom_bodyid]), type=m.geom_type, size=m.geom_size, aabb=m.geom_aabb,
                            geom_pos=m.geom_pos, geom_quat=m.geom_quat, still=still, still_pos=v.geom_xpos[still], still_mat=v.geom_xmat[still],
                            mass=float(m.body_subtreemass[item]), com=m.body_ipos[item], dt=self.dt, count=self.count, final_qpos=v.qpos.copy(), final_qvel=v.qvel.copy(),
                            final_time=v.time, goal_scorer=np.asarray(r.task.goal), **more)


def job(p):
    import mujoco as mj
    from score import run as runner
    seen, make = [], runner.build

    def build(prog, c, options, **kw):
        seen.append(Recorder())
        return make(prog, c, options, **dict(kw, observers=(*kw.get("observers", ()), seen[-1])))

    runner.build = build
    try:
        r = runner.one(dict(set="dev150", index=p["index"], controller=p["controller"], conditions=[p["condition"]]))["runs"][0]
    finally:
        runner.build = make
    ran = [z for z in seen if z.t]
    same = r["hashes"].get("final") == p["final"]
    if r["executed"] and (len(ran) != 1 or not same or r["stepper"] != "c"):
        raise RuntimeError(f"Not the run of the record: {len(ran)} robots moved, final state {r['hashes'].get('final')}, asked for {p['final']}, stepper {r['stepper']}")
    out = Path(p["out"])
    out.mkdir(parents=True, exist_ok=True)
    name = f"{p['controller']}-{p['index']:03d}-{p['condition']}"
    if ran:
        ran[0].save(out / f"{name}.npz")
        if p.get("model"):
            mj.mj_saveModel(ran[0].robot.m, str(out / f"{name}.mjb"))
    (out / f"{name}.json").write_text(json.dumps(r))
    return dict({k: p[k] for k in ("index", "controller", "condition")}, name=name, executed=r["executed"], same_final_state=same, final=r["hashes"].get("final"), mujoco=mj.__version__,
                delivered_with_touch=r["delivered_with_touch"], ticks=len(ran[0].t) if ran else 0)
