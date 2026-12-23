"""Are the words true? Every sentence that the films would say about the runs of a batch, held against their records.

Two steps. ``contacts`` repeats each run that touched something it should not (the queue does that) and keeps what touched what, when
and where: a record has only the first such pair, without its time. ``main`` then lets film/words.py speak about every run and checks each
sentence with rules of its own, which read the record and never film/words.py. A sentence without a rule counts as wrong.
"""
from pathlib import Path
import shutil
import tempfile

import numpy as np

from . import shoot

TICK = .005


def spans(rows):
    """Touching pairs as [first tick, last tick, robot part, other part, place at the first tick], a new one after a tick without contact."""
    out, last = [], {}
    for t, a, b, *place in rows:
        z = last.get((a, b))
        if z is None or t - z[1] > 1.5 * TICK:
            z = last[a, b] = [t, t, a, b, place]
            out.append(z)
        z[1] = t
    return out


def contacts(p):
    """simq entry. p: what film/shoot.py orders for one run. Keeps no take: the contacts are the result."""
    import mujoco as mj
    tmp = Path(tempfile.mkdtemp(prefix="film-"))
    try:
        said = shoot.replay("scored", p, tmp)
        m = mj.MjModel.from_binary_path(str(tmp / "model.mjb"))
        name = lambda k: m.geom(int(k)).name if k >= 0 else ""
        rows = [(float(z[0]), name(z[1]), name(z[2]), *map(float, z[3:])) for z in np.load(tmp / "take.npz")["touches"]]
    finally:
        shutil.rmtree(tmp)
    wrong, n = shoot.compare(p["record"], said["record"])
    about = {k: said["about"][k] for k in ("article", "hands", "furniture", "goal", "start")}
    return dict(ref=p["ref"], commit=p["commit"], differs=wrong, compared=n, about=about, contacts=spans(rows))


def submit(batch, name):
    """Order the contacts of every run of a finished batch that touched something."""
    from . import pick
    from score import table
    if table.unfinished([batch]):
        raise SystemExit(f"{batch} is not finished")
    runs, _ = table.load([batch])
    refs = [dict(batch=batch, controller=r["controller"], index=r["request"]["index"], condition=r["condition"]["name"], options=r["options"])
            for r in runs if r["executed"] and r["metrics"].get("interference")]
    orders = [{k: v for k, v in shoot.order(r).items() if k != "out"} for r in refs]
    print(f"{len(runs)} runs, {len(refs)} of them touched something")
    shoot.submit(name, "film.proof:contacts", orders, f"what the runs of {batch} touched, to check the words of the films")
