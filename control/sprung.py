"""Hand variant "sprung": the toe of the printed hand on the present robot. Package 5 owns the model, hardware/hand/sprung.py.

The simulated robot has this hand, and planner and controller are told so. A run asks for it with hand "sprung" (bodies/__init__.py).
"""
from hardware.hand.sprung import STIFFNESS, TRAVEL, install, sprung_tips

__all__ = ["STIFFNESS", "TRAVEL", "install", "sprung_tips"]
