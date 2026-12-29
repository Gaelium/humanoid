"""Plan with room for the errors that a first build has, before asking for the usual plan.

The usual plans keep 0.8 mm between an open pad and the article, 2 mm between carrier and article, 2.5 mm between a working hand and
the room. A first build puts the hand 6 to 8 mm low and 10 to 20 mm to the side. Here the skill is asked again and again, each
time with less extra clearance everywhere, and the first plan that is found is taken. The last question is the usual one, word for word,
so nothing that plans today is refused. Nothing is sensed and no error is known here: the sizes come from error_injection.py's text.

With more room come a few more candidates (in the skills): a top grasp 4 or 8 mm higher, a level grasp up to 8 mm further back,
a level hold on a bin 8 mm higher, the lower hold of the carton 10 mm higher, and wider jaws on a dish or bin, which then get longer to close.

The search takes robot time, counted from the collision checks of all questions (control.core.search_s). The robot stands still for it at
the start of the run (control.core.Think) and the record has the seconds under "think". The usual search is not charged anywhere.

The idea and the sizes are from study_firstbuild/roomy.py on int-check4 (3739540, ff82cb9), where the planner was patched from outside.
"""
from fable import skills

from .core import search_s

EXTRA = (.008, .005, .0025)     # m, asked for in this order
OPEN = (.044, .036, .029)       # m, jaws of two hands wider than the wall, in the same order. The usual: .022, on a bin .026
ABOVE = .0015                   # m more between open tips and the support for these: wide jaws hang lower on a slanted wall
LEVEL = -.037                   # m, a level hold on a bin: TCP so far above the rim. The usual: -.029, with the carrier 3 mm above it
LOW = (.068, .063)              # m, lower hold of the carton. The usual: .058
CLOSE, SQUEEZE = .015, 1.1      # m/s per finger, s to press


def questions(item):
    """Options of the skill, in the order in which they are tried. The last is the usual question."""
    if item in ("bowl", "plate", "bin"):
        def wide(open_):
            return dict(open=open_, grip_s=.5 * open_ / CLOSE + SQUEEZE, above=0. if item == "bin" else ABOVE)
        yield from (dict(wide(o), extra=e, checks=2500) for e, o in zip(EXTRA, OPEN))
        if item == "bin":           # and with the usual clearance to the room the higher hold alone
            yield from (dict(wide(o), level=LEVEL, checks=16000) for o in OPEN[:2])
        yield from (dict(wide(o), checks=16000) for o in OPEN)
    elif item == "handoff":
        yield from (dict(slack=e, low=LOW[0], checks=20000) for e in EXTRA)
        yield from (dict(low=low) for low in LOW)
    elif item not in ("drawer", "cupboard"):
        yield from (dict(extra=e, checks=20000) for e in EXTRA)
    yield {}


def plan(case, room, prepare=None, make=None, each=None, **options):
    """-> (program or None, last skill, its answer of ``prepare``, note). ``prepare`` is called with every new skill before it plans,
    for example rig.planner.accelerate, which a controller may not import. ``make``: who makes the skills, for example control.unfold.make. ``each``: a list that gets the checks of every question."""
    calls = tried = 0
    for more in questions(room["item"]):
        skill = (make or skills.make)(case, room, **{**options, **more})
        if skill is None:
            return None, None, None, {}
        how = prepare(skill) if prepare else None
        prog = skill.plan()
        calls += skill.p.calls
        tried += 1
        if each is not None:
            each.append(skill.p.calls)
        if prog is not None and prog.check["feasible"]:
            break
        prog = None
    note = dict(asked=tried, checks=calls, think_s=search_s(calls, how, room["item"], tried),
                extra_mm=1e3 * more.get("extra", more.get("slack", 0.)), usual=not more)
    return prog, skill, how, note           # score.controllers puts think_s into the notes of the program
