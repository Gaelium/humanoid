"""Package 6: which robot body and which hand a run uses.

``settings`` returns what is merged into the planner's case, so one scorer and one controller serve every
body. A body or hand that cannot do a task is reported as a refusal, never as an exception.
"""

BODIES = {"outboard155": {}}
HANDS = {"broad": {}, "sprung": {"variant": "sprung"}}


def settings(body="outboard155", hand="broad"):
    if body not in BODIES or hand not in HANDS:
        raise ValueError(f"Unknown body {body} or hand {hand}")
    if hand == "sprung":                        # its model must be there before the planner asks for it
        from control import sprung
        sprung.install()
    return {**BODIES[body], **HANDS[hand]}
