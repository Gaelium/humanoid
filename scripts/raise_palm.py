"""F30b same paths, taller forearm and tighter motor arrangement."""
from scripts.pack_trial import packed,expand,store


def raised(short=False,pilot=True):
    s=packed(short,pilot)
    s["common"]["bridge"]=.180
    return expand(s)


if __name__=="__main__":
    store("packraise",dict(common={},cases=raised()+raised(True)))
