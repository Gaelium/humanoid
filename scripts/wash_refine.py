"""F34f refine the complete trajectory, retaining both kinds of support."""
from scripts.pad_mount import commands,version,store

PICKS=(12,13,32,33)
STEPS=(.00025,.000125,.0000625)


def cases():
    rows=list(commands())
    return [dict(version(rows[k],0.),dt=h) for h in STEPS for k in PICKS]


if __name__=="__main__":
    store("washrelease",dict(common={},cases=cases()))
