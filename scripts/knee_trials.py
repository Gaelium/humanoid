"""F36k. Equal timing and stop at four knees and two slide scale increments."""
from robot.series import SPRINGS
from scripts.grasp_trials import save
from scripts.jaw_slots import cases as slots

SPRING=("staged","long","middle","firm")
SCALE=(100,25)
CONTROL=("staged",100)
SHIFTS=(0,-25,25,-50,50)


def cases(key,hz=8000,shift=0):
    spring,scale=key
    for i,base in enumerate(slots()):
        if base["jaw_wire"]=="loop" or base["dt"]!=1./hz:
            continue
        d=dict(base["series"],spring=spring,scale_um=scale)
        yield dict(base,series=d,observe_scale=True,shift_um=shift,slot_case=i)


def sweep():
    for scale in SCALE:
        for name in SPRING:
            yield from cases((name,scale))


def option(c):
    return c["series"]["spring"],c["series"]["scale_um"]


def choose(rows):
    options=[]
    for key in {option(r["initial"]) for r in rows}:
        subset=[r for r in rows if option(r["initial"])==key]
        if len(subset)!=8:
            raise ValueError("Incomplete spring option")
        stroke=1000*SPRINGS[key[0]].travel(36.)
        error=max(abs(r["metrics"][kind]["seat_N"]/r["initial"]["pulse"]-1.)
                  for r in subset for kind in ("native","warp"))
        if stroke<=2.90 and all(r["outcome"]=="pass" for r in subset):
            options.append((-key[1],error,stroke,key))
    if not options:
        raise ValueError("No candidate. Inspect force errors and clock phase.")
    return min(options)[-1]


def verify_cases(choice):
    for shift in SHIFTS:
        for key in dict.fromkeys((CONTROL,choice)):
            yield from cases(key,48000,shift)


def register(batch,items):
    save(batch,dict(model="axis_check",task="shaft",design="packed155",device="cpu",
                    backend="Warp and native MuJoCo"),list(items))


if __name__=="__main__":
    import sys
    if sys.argv[1:]==["select"]:
        from scripts.cloth_report import groups
        chosen=choose(groups("kneeprobe")["kneeprobe"])
        print(chosen)
        register("kneefine",verify_cases(chosen))
    else:
        register("kneeprobe",sweep())
