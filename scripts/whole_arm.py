"""F30d complete rigid-object matrix with the remote yaw transmission."""
from scripts.yaw_remote import remote,store
from scripts.pack_trial import packed
from robot.run import expand


def matrix(depth=None):
    s=packed(depth is not None,False)
    s["common"]["remote_yaw"]=True
    if depth is not None:
        s["common"]["cutback"]=depth
    for c in s["cases"]:
        if c["model"]=="sink":
            c["valve_pre"]=.271
    return s


def main():
    ref=remote()
    active=matrix()
    cases=expand(active)
    assert [cases[i] for i in [0,9,15,21,27,33,39,31,47,50]]==ref[:6]+[dict(ref[6],valve_pre=.271)]+ref[7:]
    store("packfull",active)


if __name__=="__main__":
    main()
