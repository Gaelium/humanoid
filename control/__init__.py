"""Package 3: the controller that runs on every robot.

``make`` is the one factory the scorer and the arm code call. Each option is a separate switch, off by
default, so that every idea can be scored alone. With no option it plays the planned program with the
existing dish-landing and scrub-pressure hooks fed from readings.
"""


def make(prog, spec, kin, **options):
    """``prog``: planned program. ``spec``, ``kin``: from the robot (rig.api). Returns an object with
    ``step(reading) -> Command | None``."""
    if options:
        raise ValueError(f"Unknown controller options {sorted(options)}")
    from rig.play import HookPlayer
    return HookPlayer(prog, spec, kin)
