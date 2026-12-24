"""How far off is the article that control.eye.Finder finds in a picture, and is the model Rays kinder than that? Development only, scores nothing.

    python -m plant.views jobs [FIRST] > jobs.jsonl          then simq submit --entry plant.views:one, wait, and
    python -m plant.views table BATCH [BATCH ...]

Each job is a scored run (score.run:one, dev150) with the camera on. At every exposure the same view is taken by further cameras with other hidden errors: a
picture, in which a finder without any memory looks for the article, and a place from Rays. The true place is known here and nowhere else.
"""
import json
import sys
from unittest.mock import patch

import numpy as np

from control import eye
from fable import kin

from . import camera

SEEDS = 4                       # further cameras for every view
REQUESTS = (0, 1, 2, 3, 4, 5, 6, 9, 10, 11, 13, 14)        # dev150: one of each task that is corrected, without the sink, whose article is a cup


def one(p):
    from score import run
    rows, shot, finders = [], camera.Pictures.shot, {}

    def watched(self, robot, t, tag, draws):
        c = robot.c
        if id(robot) not in finders:
            d = c["room"]
            home = np.array([d["x"] + d["drive"], d["y"], d["z"], d["yaw"]])
            finders[id(robot)] = (eye.Finder(eye.shape(c), home, d["item"] not in eye.ROUND), len(finders),
                                  [(camera.Pictures(self.z, self.tags, 1000 * p["index"] + n), camera.Rays(self.z, self.tags, 1000 * p["index"] + n)) for n in range(SEEDS)])
        find, number, others = finders[id(robot)]
        i = "ab".index(tag)
        enc = robot.servo.sensor.position()[0][6 * i:6 * i + 6]
        P, R = robot.kin[tag].fk(enc, robot.servo.sensor.odometry()[0])
        hand, body = robot.v.site(tag + "tcp"), robot.v.body("article")
        true = P + R @ (hand.xmat.reshape(3, 3).T @ (body.xpos - hand.xpos))
        axis = R @ hand.xmat.reshape(3, 3).T @ body.xmat.reshape(3, 3)[:, 0]
        yaw = float(np.arctan2(axis[1], axis[0]))
        turned = lambda a: round(float(np.degrees(kin.wrap(a - yaw))), 2)
        gap = robot.servo.gap().reshape(2, 2)[i].sum()
        for n, (a, b) in enumerate(others):
            shape = self.o.height, self.o.width
            draws_ = a.rng.normal(size=shape), a.rng.random(shape), a.rng.random((shape[0] // 7, shape[1] // 8)), a.rng.normal(size=4), .5
            x = shot(a, robot, t, tag, draws_)
            found, place = find(x.image, P, R, gap), b.shot(robot, t, tag, draws_)
            depth = float(np.median(a.look(robot, tag)[0][np.isin(a.look(robot, tag)[1], list(robot.task.object))])) if place.valid else None
            told = lambda at: np.round(1e3 * (self.o.axes @ R.T @ (at - true)), 3).tolist()       # mm: right, down, forward in the picture
            rows.append(dict(run=number, tag=tag, camera=n, t=round(t, 3), phase=robot.sent.phase, away_mm=depth and round(1e3 * depth, 1), pixels=found.pixels, why=found.why,
                             picture=told(find.home[:3] + found.error[:3]) if found.ok else None, rays=told(place.pose[:3]) if place.valid else None,
                             turn_deg=[turned(find.home[3] + found.error[3]) if found.ok and find.free[3] else None, turned(place.pose[3]) if place.valid and find.free[3] else None],
                             height_mm=round(1e3 * float(find.home[2] + found.error[2] - true[2]), 3) if found.ok else None))
        return shot(self, robot, t, tag, draws)
    with patch.object(camera.Pictures, "shot", watched):
        runs = run.one(dict(p, set="dev150"))["runs"]
    return dict(views=rows, task=runs[0]["request"]["task"], index=p["index"], delivered=[r["delivered_with_touch"] for r in runs])


def parts(errors):
    """{group: [error, ...]} -> (what stays in a group, what changes in it), root mean square per axis, mm."""
    groups = [np.array(e) for e in errors.values() if len(e) >= 3]
    if not groups:
        return None, None
    return np.sqrt(np.mean([g.mean(axis=0) ** 2 for g in groups], axis=0)), np.sqrt(np.mean([g.var(axis=0, ddof=1) for g in groups], axis=0))


def table(names):
    from simq import store
    jobs = [x["record"] for name in names for x in store.results(name) if x["status"] == "done"]
    every = {}
    for j in jobs:
        print(f"{j['task']} {j['index']}: {len({(v['run'], v['tag'], v['t']) for v in j['views']})} views, {len(j['views'])} pictures, found in {sum(v['picture'] is not None for v in j['views'])}, "
              f"Rays sends {sum(v['rays'] is not None for v in j['views'])}", end="")
        for kind in ("picture", "rays"):
            groups = {}
            for v in j["views"]:
                if v[kind] is not None:
                    groups.setdefault((j["index"], v["run"], v["tag"], v["camera"]), []).append(v[kind])
                    every.setdefault(kind, []).append((v[kind], v["away_mm"]))
            every.setdefault(kind + " groups", {}).update(groups)
            stays, new = parts(groups)
            print(f" | {kind}: stays {None if stays is None else np.round(stays, 1)} changes {None if new is None else np.round(new, 1)}", end="")
        print()
    print("Errors in mm: right, down, forward in the picture")
    for n, kind in enumerate(("picture", "rays")):
        e = np.array([x for x, _ in every[kind]])
        far = np.linalg.norm(e, axis=1)
        stays, new = parts(every[kind + " groups"])
        print(f"{kind}: {len(e)} places, root mean square {np.round(np.sqrt((e ** 2).mean(axis=0)), 2)}, stays {np.round(stays, 2)}, changes {np.round(new, 2)}, "
              f"distance half {np.median(far):.2f}, nine in ten {np.percentile(far, 90):.2f}, over 10 mm {int((far > 10).sum())}")
        turn = [v["turn_deg"][n] for j in jobs for v in j["views"] if v.get("turn_deg", [None, None])[n] is not None]
        if turn:
            print(f"    heading of long articles: {len(turn)}, root mean square {np.sqrt(np.mean(np.square(turn))):.2f} degrees")


def main():
    if sys.argv[1] == "jobs":
        for i in REQUESTS:                                          # FIRST 15: the same tasks in other rooms
            print(json.dumps(dict(index=i + (int(sys.argv[2]) if len(sys.argv) > 2 else 0), controller="known", hand="eyed", conditions=["none", "firstbuild", "firstbuild-high"], options=dict(eye=True), study=True)))
    else:
        table(sys.argv[2:])


if __name__ == "__main__":
    main()
