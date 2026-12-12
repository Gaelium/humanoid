"""Distinguish lifting-induced translation, landing error and release snag."""
from scripts.fold_bare import save,fold_settings,stock


def motions():
    for g in ("fixed","broad","round","flex"):
        common=dict(stock(False),inset=.001,gripper=g)
        for tweak in ({},dict(feed=.056),dict(feed=.056,release_gap=.014),
                      dict(feed=.056,release_gap=.014,exit_offset=-.024)):
            yield common|tweak


if __name__=="__main__":
    save("barefeed",dict(fold_settings(),profiles=True),list(motions()))
