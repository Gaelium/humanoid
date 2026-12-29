"""Carry a dish more slowly between two hands.

Two stiff arms that swing round a corner together don't follow their commands equally well. Within the first 0.4 s of the way, at up to 0.3 m/s, the distance between the hands shrank by 5 to 9 mm in the slowest and
heaviest cases seen (study 10, simulated): the dish turned from 3 to 7 degrees in the pads, or slipped out of them there. The same way in more time asks less of the pads.

The planner switch calm (score/controllers.py) names the factor. The way itself doesn't change, so nothing has to be checked again. The scorer's windows come from the program and move with it, and so do the times
of a dish that lands by the feedback of its program (as in study 12, pace, 317decd).
"""

DISHES = ("bowl", "plate")


def slower(prog, factor, names=("Transfer",)):
    """Give the segments with these names ``factor`` times their time, if two hands carry a dish. -> seconds more"""
    if prog.c["room"]["item"] not in DISHES or len(next(s.grip for s in prog.segments if s.name == "Grip")) < 2:
        return 0.
    late = 0.
    for s in prog.segments:
        more = (factor - 1.) * (s.t1 - s.t0) if s.name in names else 0.
        s.t0, late = round(s.t0 + late, 5), late + more
        s.t1 = round(s.t1 + late, 5)
    prog.path.t[:] = [prog.path.t[0], *(s.t1 for s in prog.segments)]
    prog.finish()
    hook, order = getattr(prog, "feedback", None), [s.name for s in prog.segments]
    if hasattr(hook, "SOFT"):
        t = prog.path.t
        hook.begin, hook.drop = t[order.index("Tare")], t[order.index("Tare") + 1]
        hook.lift, hook.land, hook.release = (t[order.index(k)] for k in ("Lift", "Land", "Release"))
        hook.reset()
    return round(late, 2)
