"""F27a free evolution before the hands can touch the cloth."""
from scripts.fold_bare import stock,fold_settings,save


def starts():
    return [dict(amplitude=a,incline=g,seed=55000+i)
            for i,g in enumerate((0.,0.,12.,-20.)) for a in (.90,1.30,1.65)]


def settings():
    c=dict(fold_settings(),model="loose",task="drop",**stock(False))
    for key in ("profiles","speed_trace","order","travel","inspect_faces"):
        c.pop(key,None)
    c["start_label"]="Free drop / no fixture"
    return c


if __name__=="__main__":
    save("wrinklecpu",dict(settings(),device="cpu"),starts()[1:2])
    save("wrinkle",settings(),starts())
