"""The entry of the lists of study 17 and of the judge of round 8 (study17/jobs.py, judge8/lists.py), kept so that they can be asked again. The world side of the option sight, which stood here until 30 December 2026,
is plant/frames.py now and part of the scored robot, and score.run:one plays these jobs itself. Two things of an old job are said in another way there:

    "world": {"turned": true}       conditions firstbuild-turned and mid-turned (score/conditions.py). The record names them so
    runs[n]["sight"]                runs[n]["metrics"]["sight"]
"""


def renewed(p):
    """An old job in the words of today."""
    p = dict(p)
    world = p.pop("world", None) or {}
    if set(world) - {"turned"}:
        raise ValueError(f"world was turned or nothing: {world}")
    if world.get("turned"):
        p["conditions"] = [f"{n}-turned" for n in p["conditions"]]
    return p


def one(p):
    from score import run
    return run.one(renewed(p))
