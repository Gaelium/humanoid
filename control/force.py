"""Squeeze an article whose weight and friction nobody saw as hard as the heaviest and slickest of its kind would need it.

A depth frame shows neither. The room that the camera controller believes says friction .50 and the mass of the nominal article, so fable.skills.squeeze asks for the 9 N of the usual
grasp for every round article, two hands on a dish hold it with 6 N per jaw, and on a bin with 11 N. In 432 stored runs of once01 and dev150 the article slipped in 38 of the 144 whose true
need was above 9 N and in 0 of the 288 others (study of 27 December 2026). Here the squeeze is set for the worst case instead. The way of the hands stays the same to the last bit, and no
article gets less than before. The controller that is told the room knows weight and friction and never comes here.

A dish gets the firmer squeeze only in the air, from the lift until it hovers over its place (fable.skills_bimanual.Landing). Its wall leans outward and the hands close at 25 degrees, so a part of
the squeeze pushes the dish down: with 11 N from the grip on, one plate stood on the table with 33 N instead of 9, and one bowl was lost by it (p3j-force1). The slips that were looked at, of a
bowl and of a bin, begin in the air as well.

UNTESTED: nothing breaks in the simulation. 22 N per jaw on a thin cup are therefore only known to hold it, not to leave it whole (score/controllers.py, ASSUMES).
"""
ROUND = "cup", "mug", "shelf", "sink", "rack"      # held by one hand on their round wall
DISHES = "bowl", "plate"
MOST = 22.              # N per jaw, the most that fable.skills.squeeze ever asks for
TO = 165.               # degrees between two hands: from here on a dish hangs on the line between them
DISH, BIN = 11., 16.    # N per jaw of two hands: what fable.skills_bimanual uses on dishes that hang to one side, and half as much again as on a bin


def beside(prog, to=TO):
    """Do two hands hold this dish on the half of its rim that faces the robot, 135 or 158 degrees apart? Then it hangs beside the line between them, and friction alone carries that moment."""
    hold = str(prog.notes.get("holds", ""))
    return "/" in hold and float(hold.split("/")[1]) < to


def tighten(prog, room, round=MOST, dish=DISH, bin=BIN, near=None, to=TO, box=None):
    """Changes the squeeze of a finished program. ``near``: N for a dish that hangs beside the line between the hands (beside), instead of ``dish``, unless control/both.py planned it. ``to``: degrees between the hands from which on it no longer hangs beside.
    ``box``: N per jaw for the carton that goes from hand to hand, off by default. It is held with 12 N whatever it weighs; the heaviest and slickest in four development sets need 7.9 for its weight alone, and
    what tilts it comes on top. -> note for the record."""
    k, was = room["item"], float(prog.effort)
    if near and k in DISHES and beside(prog, to) and prog.notes.get("last") != "both":     # not on a plan that only control/both.py found: with 22 N dev150 138 was lost at 2 of 4 conditions, with 11 at 1
        dish = near
    want = round if k in ROUND else dish if k in DISHES else bin if k == "bin" else box if k == "handoff" else None
    if want is None:
        return dict(on=False, why="its squeeze comes neither from weight nor from friction", was=was)
    if not 0. < want <= MOST:
        raise ValueError(f"No jaw squeezes with {want} N here: more than 0 and at most {MOST:g}")
    prog.effort = now = max(was, float(want))
    if "force" in prog.notes:                   # two hands: their program says it there as well
        prog.notes["force"] = now
    hook = getattr(prog, "feedback", None)
    if hasattr(hook, "hold") and now > was:     # a dish: firm in the air, as before while it stands on something
        hook.hold, hook.usual, hook.grip = now, was, was
    return dict(on=now > was, was=was, now=now)
