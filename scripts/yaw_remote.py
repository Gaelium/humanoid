"""F30c. Match the two ten-case pilots and repeat only the valve approach."""
from scripts.pack_trial import packed,expand,store


def remote(short=False,pilot=True):
    s=packed(short,pilot)
    s["common"]["remote_yaw"]=True
    return expand(s)


def cases():
    a,b=remote(),remote(True)
    return a+b+[dict(k[6],valve_pre=.271) for k in (a,b)]


if __name__=="__main__":
    store("packremote",dict(common={},cases=cases()))
