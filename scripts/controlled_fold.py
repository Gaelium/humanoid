"""F24c. Release translation and landing distance independently of guide dynamics."""
from scripts.fold_bare import save,fold_settings,stock


def carriage():
    return dict(reflected_kg=.04,axial_damping=58.)


def edits():
    # Hold the landing constant for the first three mechanical comparisons.
    yield {}
    yield dict(reflected_kg=.04)
    yield carriage()
    # Measure release gap and terminal position on the same slider.
    for gap in (.014,.048):
        for shift in (-.024,-.012,0.):
            if gap==.014 and shift==-.024:
                continue
            yield carriage()|dict(release_gap=gap,exit_offset=shift)
    # Keep the forward finger near its opening position as the jaw backs away.
    for h in (.018,.009):
        for dx in (0.,-.018):
            yield carriage()|dict(release_gap=.048,exit_offset=-.012,release_height=h,release_shift=dx)


def cases():
    for g in ("round","fixed"):
        keys=set()
        for change in edits():
            case=stock(False)|dict(feed=.056,inset=.001,release_gap=.014,exit_offset=-.024,
                                   gripper=g,release_height=.018,release_shift=0.)|change
            key=str(sorted(case.items()))
            if key not in keys:
                keys.add(key)
                yield case


if __name__=="__main__":
    settings=dict(fold_settings(),profiles=True,speed_trace=True,speed_gate=True)
    save("bareplace",settings,list(cases()))
