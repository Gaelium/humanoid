"""Order free-heading spoon searches by the room left for the withdrawing jaws."""
from contextlib import contextmanager
from math import cos, hypot, pi, sin
from unittest.mock import patch

from .co_run import require


def rectangle(x,y,hx,hy):
    """Euclidean distance from a point to a closed axis-aligned rectangle."""
    return hypot(max(abs(x)-hx,0.),max(abs(y)-hy,0.))


def clearance(d,goal,turn,half,offset):
    """Conservative planar heuristic for straight down grips, in metres.

    An open hand must pass the neighbor when the spoon is already
    down. Bound both jaws and the gap between them by one rectangle.
    Ignore upper links and overhangs here. The original continuous
    path validation remains mandatory for every selected candidate.
    """
    length,width = d["dims"][:2]
    angle = d["yaw"]+turn
    c,s = cos(angle),sin(angle)
    jaw = .5*min(.104,.60*width+.026)+.016
    room = 1.
    for dx,dy,_ in d["neighbors"]:
        u,v = dx-goal[0],dy-goal[1]
        x,y = c*u+s*v, -s*u+c*v
        handle = rectangle(x,y,.40*length,.30*width)
        bowl = hypot(x-.375*length,y)-max(.15*length,.78*width)
        fingers = rectangle(x-offset,y,half,jaw)
        room = min(room,min(handle,bowl,fingers)-.029)
    return room


def choose(d,goals,half,turns,need):
    """Return one preferred physical rotation. No seed or trial labels enter."""
    require(d["item"]=="spoon" and 0.<half<.1 and 0.<need<=.015 and len(goals)>0)
    a = d["dims"][0]
    offsets = (-.05*a,-.20*a,.10*a)
    def rank(theta):
        gap = max(clearance(d,p,theta,half,h) for h in offsets for p in goals)
        # Beyond design clearance, prefer the least wrist rotation.
        return min(gap,need),-abs(theta)
    base = (0.,*turns)
    candidates = [*base,*(i*pi/180. for i in range(-89,90) if i)]
    winner = max(candidates,key=rank)
    score = rank(winner)[0]
    if score <= rank(0.)[0]+.0005:
        winner = 0.
    return dict(turn=winner,preferred_m=rank(winner)[0],initial_m=rank(0.)[0],
                original_m=max(rank(t)[0] for t in base),half_width_m=half)


def preference(skill):
    import numpy as np
    from fable import skills
    require(type(skill) is skills.PickPlace and not skill.w.tied and skill.turns
            and skill.room["item"]=="spoon" and skill.p.calls==0)
    d = skill.room
    start = np.array([d["x"]+d["drive"],d["y"],d["z"]])
    point,theta = skills.goal_pose(d)
    require(theta==0.)
    offsets = [(p-start)[:2].tolist() for p in skill.placements(start,point)]
    return choose(d,offsets,skill.pad,skills.TURNS,skill.p.need)


@contextmanager
def order(skill,angle):
    """Reuse the frozen search loop. Change just its heading order and log the real turn.

    In Fable 9824e71, PickPlace.search adds turns to the initial heading
    returned by goal_pose. PickPlace.program records the increment as
    turn_deg. Keep goal position fixed and give program the actual turn.
    All incoming geometry and the motion.destination scorer stay untouched.
    """
    from fable import skills
    if angle==0.:
        yield
        return
    require(abs(angle)<=pi/2 and skill.room["item"]=="spoon")
    goal = skills.goal_pose
    emit = skill.program
    def preferred(room):
        p,t = goal(room)
        require(t==0.)
        return p,angle
    def actual(best):
        c,data = best
        data = dict(data,turn=data["turn"]+angle)
        return emit((c,data))
    # Restore all seven originals after the prefix, except exact duplicates.
    tail = tuple(t-angle for t in (0.,*skills.TURNS) if abs(t-angle)>1.e-12)
    with patch.object(skills,"goal_pose",preferred),patch.object(skills,"TURNS",tail), \
            patch.object(skill,"program",actual):
        yield


def install(skill):
    plan = skill.plan
    data = preference(skill)
    def run():
        with order(skill,data["turn"]):
            return plan()
    skill.plan = run
    return data
