"""Squeeze an article whose weight and friction nobody saw as hard as the heaviest and slickest of its kind would need it.

A depth frame shows neither. The room that the camera controller believes says friction .50 and the mass of the nominal article, so fable.skills.squeeze asks for the 9 N of the usual
grasp for every round article, two hands on a dish hold it with 6 N per jaw, and on a bin with 11 N. In 432 stored runs of once01 and dev150 the article slipped in 38 of the 144 whose true
need was above 9 N and in 0 of the 288 others (study of 27 December 2026). Here the squeeze is set for the worst case instead. The way of the hands stays the same to the last bit, and no
article gets less than before. The controller that is told the room knows weight and friction and never comes here.

A dish is let go gently: once its support is felt, fable.skills_bimanual.Landing eases the squeeze by 12 N/s to 4.5 N. From 6 N that takes 0.13 s, from 11 N 0.54 s, and all the while the
hands go on down and press the dish on its support: in p3j-force1 with 33 N instead of 9 (plate homesfive 252), and bowl homesfour 69 was lost by it. So here it eases faster, in the same 0.13 s.

UNTESTED: nothing breaks in the simulation. 22 N per jaw on a thin cup are therefore only known to hold it, not to leave it whole (score/controllers.py, ASSUMES).
"""
ROUND = "cup", "mug", "shelf", "sink", "rack"      # held by one hand on their round wall
DISHES = "bowl", "plate"
MOST = 22.              # N per jaw, the most that fable.skills.squeeze ever asks for
DISH, BIN = 11., 16.    # N per jaw of two hands: what fable.skills_bimanual uses on dishes that hang to one side, and half as much again as on a bin


def tighten(prog, room, round=MOST, dish=DISH, bin=BIN):
    """Changes the squeeze of a finished program. -> note for the record."""
    k, was = room["item"], float(prog.effort)
    want = round if k in ROUND else dish if k in DISHES else bin if k == "bin" else None
    if want is None:
        return dict(on=False, why="its squeeze comes neither from weight nor from friction", was=was)
    if not 0. < want <= MOST:
        raise ValueError(f"No jaw squeezes with {want} N here: more than 0 and at most {MOST:g}")
    prog.effort = now = max(was, float(want))
    if "force" in prog.notes:                   # two hands: their program says it there as well
        prog.notes["force"] = now
    hook = getattr(prog, "feedback", None)
    if hasattr(hook, "hold"):                   # the landing of a dish eases from the squeeze that it was made with, and in the same time as from that one
        hook.hold = hook.grip = now
        if now > was > hook.SOFT:
            hook.EASE *= (now - hook.SOFT) / (was - hook.SOFT)
    return dict(on=now > was, was=was, now=now)
